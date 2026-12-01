"""Command line interface.

``python -m meridianatc`` with no arguments starts the radio.
"""

from __future__ import annotations

import argparse
import contextlib
import sys
import threading
import time
from pathlib import Path

import yaml

try:
    from rich.console import Console
    from rich.panel import Panel
    from rich.table import Table
except ModuleNotFoundError:  # test environments install the CLI's light deps only
    class Console:
        """Small stdout fallback used when Rich is not installed."""

        def print(self, *objects, **_kwargs) -> None:
            print(*objects)

        def rule(self, title: str = "", **_kwargs) -> None:
            print(title)

        def input(self, prompt: str = "", **_kwargs) -> str:
            return input(prompt)

    class Panel:
        def __init__(self, renderable, *_, **__):
            self.renderable = renderable

        def __str__(self) -> str:
            return str(self.renderable)

    class Table:
        def __init__(self, *_, title: str = "", **__):
            self.title = title
            self.rows = []

        def add_column(self, *_args, **_kwargs) -> None:
            return None

        def add_row(self, *values, **_kwargs) -> None:
            self.rows.append(values)

        def __str__(self) -> str:
            lines = [self.title] if self.title else []
            lines.extend("  ".join(str(value) for value in row)
                         for row in self.rows)
            return "\n".join(lines)

from . import __version__, logs
from .audio.voices import VoicesMissing
from .config import CONFIG_PATH, Config
from .navdata.channels import channel_name
from .navdata.db import POSITION_SUFFIX, NavDB
from .paths import command_hint, log_dir
from .paths import resolve as _resolve

console = Console()

from .cli_cmds import (
    HELP, STYLES, _add_frequency, _apply_overrides, _audit_frequencies,
    _cabin_test, _checklist_row, _coerce, _configured_synth, _console_loop,
    _controllers_why, _enroute_reason, _fir_frequencies, _frequencies_from_sim,
    _port, _print_event, _report_tug, _route_reason, _set_fields, _set_flight,
    _show_frequencies, _show_position, _speak_once, _tail_json, _tail_lines,
    _traffic_against_the_simulator, _who_is_on,
    cmd_app, cmd_atis, cmd_controllers, cmd_devices, cmd_doctor, cmd_freq,
    cmd_gsx, cmd_gui, cmd_logs, cmd_online, cmd_run, cmd_say, cmd_setup,
    cmd_simbrief, cmd_sound_test, cmd_traffic, cmd_xplane_plugin,
    console,
)

def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog="meridianatc",
        description="Local air traffic control for Microsoft Flight Simulator.",
    )
    parser.add_argument("--config", default=str(CONFIG_PATH),
                        help="path to config.yaml")
    # The same number the executable carries in its version resource, so a
    # report that says "Defender ate 1.0.0" names a build that can be found.
    parser.add_argument("--version", action="version",
                        version=f"MeridianATC {__version__}")
    sub = parser.add_subparsers(dest="command")
    xp_plugin = sub.add_parser("xplane-plugin", help="install or remove the X-Plane traffic plugin")
    xp_plugin.add_argument("action", choices=("install", "uninstall"))
    xp_plugin.add_argument("--to", help="explicit X-Plane 12 installation root")
    xp_plugin.add_argument("--from", dest="source", help="built MeridianATC plugin folder")
    xp_plugin.add_argument("--check", action="store_true", help="show targets without changing files")
    xp_plugin.set_defaults(func=cmd_xplane_plugin)

    run = sub.add_parser(
        "console", aliases=["run"],
        help="start the radio in the terminal, with no window",
    )
    for target in (run, parser):
        target.add_argument("--callsign", help="e.g. DAL1234 or N172SP")
        target.add_argument("--aircraft", help="ICAO type, e.g. B739")
        target.add_argument("--departure", help="departure ICAO")
        target.add_argument("--destination", help="destination ICAO")
        target.add_argument("--ptt", help="push-to-talk key")
        target.add_argument("--no-sim", action="store_true",
                            help="do not connect to the simulator")
        target.add_argument("--no-radio-effects", action="store_true",
                            help="play voices without the radio effect chain")
    run.set_defaults(func=cmd_run)

    setup = sub.add_parser("setup", help="download nav data, voices and models")
    setup.add_argument("--force", action="store_true", help="re-download everything")
    setup.add_argument("--hq", action="store_true",
                       help="also fetch the voice-cloning model (2 GB; needs "
                            "a card, or patience)")
    setup.add_argument("--vatglasses", action="store_true",
                       help="also download the VatGlasses en-route sectors "
                            "(CC BY-NC-SA 4.0, non-commercial use only)")
    setup.add_argument("--all-voices", action="store_true",
                       help="download the full voice set rather than the core set")
    setup.set_defaults(func=cmd_setup)

    app = sub.add_parser("app", help="start the radio in its own window (default)")
    app.set_defaults(func=cmd_app)

    gui = sub.add_parser(
        "gui",
        help="serve the same panel to a browser, for a second screen or a tablet",
    )
    gui.add_argument("--host", default="127.0.0.1",
                     help="0.0.0.0 to reach it from a tablet on the same network")
    gui.add_argument("--port", type=_port, default=8787)
    gui.add_argument("--no-browser", action="store_true",
                     help="do not open a browser window")
    for target in (app, gui):
        target.add_argument("--callsign")
        target.add_argument("--aircraft")
        target.add_argument("--departure")
        target.add_argument("--destination")
        target.add_argument("--ptt")
        target.add_argument("--no-sim", action="store_true")
        target.add_argument("--no-radio-effects", action="store_true")
    gui.set_defaults(func=cmd_gui)

    doctor = sub.add_parser("doctor", help="check the installation")
    doctor.set_defaults(func=cmd_doctor)

    devices = sub.add_parser("devices", help="list audio and controller devices")
    devices.set_defaults(func=cmd_devices)

    controllers = sub.add_parser(
        "controllers", help="list game controllers, or write a report to "
                            "attach to an issue")
    controllers.add_argument("--report", action="store_true",
                             help="write every HID device, what SDL lists "
                                  "under each setting, and the buttons "
                                  "pressed, to one file")
    controllers.add_argument("--seconds", type=float, default=10.0,
                             help="how long the report records presses")
    # Internal: one SDL configuration in a fresh process, for the report.
    controllers.add_argument("--probe", help=argparse.SUPPRESS)
    controllers.add_argument("--out", help=argparse.SUPPRESS)
    controllers.set_defaults(func=cmd_controllers)

    sound = sub.add_parser("sound-test",
                           help="play a tone and a controller transmission")
    sound.add_argument("--airport", default="KJFK")
    sound.set_defaults(func=cmd_sound_test)

    freq = sub.add_parser("freq", help="show, check or correct frequencies")
    freq.add_argument("airport", nargs="?",
                      help="the airport to show; omit with --audit")
    freq.add_argument("--add", nargs=2, metavar=("POSITION", "MHZ"),
                      help="record a frequency the published data lacks, "
                           "e.g. --add GND 123.605")
    freq.add_argument("--name", help="what the controller is called on it")
    freq.add_argument("--note", help="where you got it from")
    freq.add_argument("--from-sim", action="store_true",
                      help="take the airport's frequencies from the running "
                           "simulator, replacing the published ones")
    freq.add_argument("--audit", action="store_true",
                      help="check every frequency in the database")
    freq.add_argument("--fix", action="store_true",
                      help="with --audit, put unselectable channels back on "
                           "the grid")
    freq.set_defaults(func=cmd_freq)

    brief = sub.add_parser("simbrief", help="read the latest SimBrief plan")
    brief.add_argument("user", nargs="?",
                       help="SimBrief username or pilot ID; "
                            "defaults to simbrief.username")
    brief.add_argument("--save", action="store_true",
                       help="write the flight into config.yaml")
    brief.set_defaults(func=cmd_simbrief)

    gsx = sub.add_parser("gsx", help="what the ground handling is doing")
    gsx.set_defaults(func=cmd_gsx)

    traffic = sub.add_parser("traffic", help="check the traffic outside a flight")
    traffic.add_argument("--live", action="store_true",
                         help="the real aeroplanes from the ADS-B feed")
    traffic.add_argument("--dry-run", action="store_true",
                         help="no simulator: log what would be drawn")
    traffic.add_argument("--airport", default="",
                         help="the field to look round (ICAO)")
    traffic.add_argument("--minutes", type=float, default=5.0)
    traffic.set_defaults(func=cmd_traffic)

    atis = sub.add_parser("atis", help="generate an airport's ATIS")
    atis.add_argument("airport")
    atis.add_argument("--play", action="store_true", help="also speak it")
    atis.set_defaults(func=cmd_atis)

    online = sub.add_parser(
        "online", help="who is on VATSIM or IVAO right now")
    online.add_argument("airport", nargs="?", default="",
                        help="only this field, by ICAO code")
    online.add_argument("--provider", default="",
                        help="vatsim or ivao, overriding the config")
    online.set_defaults(func=cmd_online)

    logs_cmd = sub.add_parser(
        "logs", help="read the log, or the radio transcript, back")
    logs_cmd.add_argument(
        "what", nargs="?", default="radio",
        choices=("radio", "arrival", "crew", "app", "json", "where"),
        help="radio: the transcript with what the parser made of each call; "
             "arrival: why the controllers did what they did unprompted -- "
             "approach data, descents, clearances, go-arounds, weather "
             "source -- beside what they said; "
             "crew: why the cabin said what it said, and why it said nothing; "
             "app: the application log; json: the same as JSON lines; "
             "where: which files exist and how big they are")
    logs_cmd.add_argument("-n", "--lines", type=int, default=40,
                          help="how many of the most recent lines to show")
    logs_cmd.add_argument("--language", default="",
                          help="only transmissions in this language")
    logs_cmd.set_defaults(func=cmd_logs)

    say = sub.add_parser("say", help="speak one transmission, to audition a voice")
    say.add_argument("text")
    say.add_argument("--airport", required=True)
    say.add_argument("--position", default="TWR",
                     choices=["DEL", "GND", "TWR", "APP", "DEP", "CTR", "ATIS"])
    say.add_argument("--save", help="write a WAV file instead of playing")
    say.set_defaults(func=cmd_say)

    return parser


def main(argv: list[str] | None = None) -> int:
    parser = build_parser()
    args = parser.parse_args(argv)
    if getattr(args, "func", None) is None:
        args.command = "app"
        args.func = cmd_app
    try:
        return args.func(args)
    except KeyboardInterrupt:
        return 130
    except yaml.YAMLError as exc:
        mark = getattr(exc, "problem_mark", None)
        where = f" at line {mark.line + 1}, column {mark.column + 1}" if mark else ""
        console.print(f"Invalid YAML configuration{where}. Check indentation and quoted values.")
        return 1
    except (OSError, ValueError) as exc:
        console.print(logs.scrub(str(exc)), markup=False)
        return 1


if __name__ == "__main__":
    sys.exit(main())
