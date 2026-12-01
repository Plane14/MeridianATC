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

from .. import __version__, logs
from ..audio.voices import VoicesMissing
from ..config import CONFIG_PATH, Config
from ..navdata.channels import channel_name
from ..navdata.db import POSITION_SUFFIX, NavDB
from ..paths import command_hint, log_dir
from ..paths import resolve as _resolve

console = Console()

STYLES = {
    "pilot": "bold cyan",
    "atc": "bold green",
    "atis": "green",
    "info": "dim",
    "error": "bold red",
}


def _print_event(event) -> None:
    style = STYLES.get(event.kind, "")
    stamp = time.strftime("%H:%M:%S", time.localtime(event.at))
    if event.kind == "pilot":
        console.print(f"[dim]{stamp}[/dim] [{style}]YOU[/{style}]  {event.text}")
    elif event.kind in ("atc", "atis"):
        who = event.speaker or "ATC"
        console.print(f"[dim]{stamp}[/dim] [{style}]{who}[/{style}]")
        console.print(f"         {event.text}")
    elif event.kind == "error":
        console.print(f"[dim]{stamp}[/dim] [{style}]!![/{style}]   {event.text}")
    else:
        console.print(f"[dim]{stamp}  {event.text}[/dim]")


# --------------------------------------------------------------------------
# commands
# --------------------------------------------------------------------------



def _set_fields(source, rest: str, engine) -> None:
    if not hasattr(source, "update"):
        console.print("[yellow]The simulator is driving the aircraft state.[/yellow]")
        return
    fields = {}
    for token in rest.split():
        key, _, value = token.partition("=")
        if not value:
            continue
        fields[key] = _coerce(value)
    if not fields:
        console.print("[red]Usage: /state altitude_ft=12000 on_ground=False[/red]")
        return
    try:
        source.update(**fields)
    except (AttributeError, ValueError) as exc:
        console.print(f"[red]{exc}[/red]")
        return
    # Do not refresh the engine here. The situation loop compares its last
    # reading with the next one to see movement; refreshing now would make
    # this manual position both readings, and no arrival/vector watcher
    # would ever observe the aircraft closing in no-sim testing.
    console.print(f"[dim]set {', '.join(f'{k}={v}' for k, v in fields.items())}[/dim]")


def _set_flight(engine, rest: str) -> None:
    fields = {}
    for token in rest.split():
        key, _, value = token.partition("=")
        if value:
            fields[key] = _coerce(value)
    for key, value in fields.items():
        if hasattr(engine.config.flight, key):
            setattr(engine.config.flight, key, value)
        else:
            console.print(f"[red]Unknown flight field {key!r}.[/red]")
            return
    engine.begin_session()


def _coerce(value: str):
    low = value.lower()
    if low in ("true", "yes", "on"):
        return True
    if low in ("false", "no", "off"):
        return False
    try:
        return int(value)
    except ValueError:
        pass
    try:
        return float(value)
    except ValueError:
        return value


def _apply_overrides(config: Config, args) -> None:
    # For this run only: a save from the Settings screen writes the file's
    # own values back for these (Config.override).
    if args.callsign:
        config.override("flight.callsign", args.callsign)
    if args.aircraft:
        config.override("flight.aircraft_type", args.aircraft)
    if args.departure:
        config.override("flight.departure", args.departure.upper())
    if args.destination:
        config.override("flight.destination", args.destination.upper())
    if args.ptt:
        config.override("ptt.key", args.ptt)
    if args.no_sim:
        config.override("sim.enabled", False)
    if args.no_radio_effects:
        config.override("audio.radio_effects", False)


# --------------------------------------------------------------------------


def _port(value: str) -> int:
    try:
        port = int(value)
    except ValueError as exc:
        raise argparse.ArgumentTypeError("port must be a whole number from 1 to 65535") from exc
    if not 1 <= port <= 65535:
        raise argparse.ArgumentTypeError("port must be from 1 to 65535")
    return port


