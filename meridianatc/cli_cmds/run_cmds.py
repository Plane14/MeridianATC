from __future__ import annotations

import contextlib
import sys
import threading
import time
import webbrowser
from pathlib import Path
import yaml

from .common import (
    CONFIG_PATH, Config, Console, NavDB, Panel, STYLES, Table,
    __version__, _apply_overrides, _coerce, _port, _print_event,
    _resolve, _set_fields, _set_flight, command_hint, channel_name,
    console, log_dir, logs, POSITION_SUFFIX, VoicesMissing,
)


def _cli():
    import meridianatc.cli as c
    return c

def cmd_app(args) -> int:
    """Start the radio in its own window.

    The default way in. Everything runs in this one process and nothing is
    reachable from the network; ``gui`` is the version that serves the same
    panel to a browser or a tablet instead.
    """
    from .. import desktop

    config = _cli().Config.load(args.config)
    _apply_overrides(config, args)
    _cli().logs.configure(config)

    ok, why = desktop.available()
    if not ok:
        console.print(f"[red]{why}[/red]")
        return 1

    def ready(engine, api) -> None:
        if engine is None:
            # Nothing is downloaded yet, so the window has opened on the
            # setup panel. Which is the whole point: the person who needs
            # this message is looking at a window, not at this terminal.
            console.print(Panel(
                "[bold]MeridianATC[/bold] -- first run\n"
                "Nothing has been downloaded yet.\n"
                "Press [bold]Download[/bold] in the window, then start "
                "MeridianATC again.\n"
                f"[dim]or run {command_hint('setup')} here instead[/dim]",
                border_style="yellow",
            ))
            return
        console.print(Panel(
            "[bold]MeridianATC[/bold] -- local ATC for Microsoft Flight Simulator\n"
            "the window is open; close it to stop\n"
            f"push to talk: hold [bold]{config.ptt.key}[/bold] anywhere, "
            "or [bold]space[/bold] in the window",
            border_style="green",
        ))

    try:
        return desktop.run(config, connect_sim=not args.no_sim, on_ready=ready)
    except FileNotFoundError as exc:
        console.print(f"[red]{exc}[/red]")
        console.print(f"Run [bold]{command_hint('setup')}[/bold] first.")
        return 1
    except RuntimeError as exc:
        console.print(f"[red]{exc}[/red]")
        return 1


def cmd_gui(args) -> int:
    """Start the engine and serve the panel in a browser."""
    import webbrowser

    from ..engine import Engine
    from ..web.server import Broadcaster, event_sink, serve, serve_setup

    config = _cli().Config.load(args.config)
    _apply_overrides(config, args)
    _cli().logs.configure(config)

    if args.host not in ("127.0.0.1", "localhost", "::1"):
        # The API carries no login: anybody who can reach the port can fly
        # the session -- retune the radio, change settings, apply updates.
        console.print(
            f"[yellow]Serving the panel on {args.host}:{args.port} -- "
            "everyone on the network has full, unauthenticated control.[/yellow]")

    broadcaster = Broadcaster()
    url = f"http://{args.host if args.host != '0.0.0.0' else 'localhost'}:{args.port}"
    try:
        engine = Engine(config, _cli().NavDB(), event_sink(broadcaster))
    except FileNotFoundError:
        # Nothing is downloaded yet. Serving the setup panel is a better
        # answer than printing "run meridianatc setup" to a terminal the pilot
        # is not looking at -- they opened a window, so the window is where
        # the answer belongs.
        console.print(Panel(
            "[bold]MeridianATC[/bold] -- first run\n"
            "Nothing has been downloaded yet.\n"
            f"open [bold]{url}[/bold] and press Download\n"
            f"[dim]or run {command_hint('setup')} here instead[/dim]",
            border_style="yellow",
        ))
        if not args.no_browser:
            threading.Timer(1.0, lambda: webbrowser.open(url)).start()
        with contextlib.suppress(KeyboardInterrupt):
            serve_setup(config, broadcaster, args.host, args.port)
        return 1

    console.print(Panel(
        "[bold]MeridianATC[/bold] -- local ATC for Microsoft Flight Simulator\n"
        f"panel: [bold]{url}[/bold]\n"
        f"push to talk: hold [bold]{config.ptt.key}[/bold] anywhere, "
        "or [bold]space[/bold] on the page\n"
        "[dim]ctrl-c here to stop[/dim]",
        border_style="green",
    ))

    try:
        engine.warm()
        engine.start(connect_sim=not args.no_sim)
        if not args.no_browser:
            threading.Timer(1.0, lambda: webbrowser.open(url)).start()
        serve(engine, broadcaster, args.host, args.port)
    except KeyboardInterrupt:
        pass
    finally:
        engine.stop()
    return 0


def cmd_run(args) -> int:
    """Start the radio."""
    from ..engine import Engine

    config = _cli().Config.load(args.config)
    _apply_overrides(config, args)
    _cli().logs.configure(config)

    try:
        engine = Engine(config, _cli().NavDB(), _print_event)
    except FileNotFoundError as exc:
        console.print(f"[red]{exc}[/red]")
        console.print(f"Run [bold]{command_hint('setup')}[/bold] first.")
        return 1

    console.print(Panel(
        "[bold]MeridianATC[/bold] -- local ATC for Microsoft Flight Simulator\n"
        f"push to talk: [bold]{config.ptt.key}[/bold]   "
        "type [bold]/help[/bold] for commands, [bold]/quit[/bold] to exit",
        border_style="green",
    ))

    try:
        engine.warm()
        engine.start(connect_sim=not args.no_sim)
        _console_loop(engine)
    except (KeyboardInterrupt, EOFError):
        console.print()
    finally:
        engine.stop()
    return 0


HELP = """
[bold]Commands[/bold]
  /say <text>        Speak to the current controller by typing instead of talking
  /tune <mhz>        Check who is on a frequency; sets COM1 only when no
                     simulator is connected (otherwise tune it in the aircraft)
  /atis [ICAO] [lang]   Play the ATIS, optionally in a given language
  /freq [ICAO]       Show frequencies near you or at an airport
  /who               Who is listening on the current frequency
  /where             Aircraft position and phase
  /state k=v ...     Set aircraft state by hand (no simulator), e.g.
                     /state altitude_ft=12000 on_ground=False
  /flight k=v ...    Set the flight, e.g. /flight callsign=DAL1234 destination=KBOS
  /stats             How transmissions are being understood
  /help  /quit
"""


def _console_loop(engine) -> None:
    while True:
        try:
            line = console.input("[bold]> [/bold]").strip()
        except (KeyboardInterrupt, EOFError):
            break
        if not line:
            continue
        if not line.startswith("/"):
            engine.emit("pilot", line)
            engine.handle_text(line)
            continue

        command, _, rest = line[1:].partition(" ")
        command = command.lower()
        rest = rest.strip()

        if command in ("quit", "exit", "q"):
            break
        if command == "help":
            console.print(HELP)
        elif command == "say":
            if rest:
                engine.emit("pilot", rest)
                engine.handle_text(rest)
        elif command == "tune":
            try:
                mhz = float(rest)
            except ValueError:
                console.print("[red]Usage: /tune 121.90[/red]")
                continue
            if hasattr(engine.source, "update"):
                engine.source.update(com1_active=mhz)
                engine.refresh_state()
                engine.tune(mhz)
                _who_is_on(engine, mhz)
            else:
                # The simulator owns COM1 and the situation loop follows it, so
                # setting it here would be undone within a quarter second.
                # Say so rather than appearing to work and then reverting.
                console.print(
                    "[yellow]COM1 is driven by the simulator.[/yellow] "
                    f"Tune {mhz:.3f} in the aircraft radio and it will be "
                    "picked up automatically."
                )
                _who_is_on(engine, mhz)
        elif command == "atis":
            # "/atis LFPO fr" or "/atis fr" for the current field.
            words = rest.split()
            language = None
            from ..atc.language import SPOKEN_HERE

            if words and words[-1].lower() in SPOKEN_HERE:
                language = words.pop().lower()
            engine.play_atis(words[0].upper() if words else None, language)
        elif command == "freq":
            _show_frequencies(engine, rest.upper())
        elif command == "who":
            station = engine.station
            if station is None:
                console.print("[dim]Nobody is listening on this frequency.[/dim]")
            else:
                console.print(
                    f"{station.callsign}  {station.mhz:.3f}  "
                    f"{station.ident}  {station.distance_nm:.1f} NM"
                )
        elif command == "where":
            _show_position(engine)
        elif command == "stats":
            console.print(engine.understanding.describe())
            console.print(engine.understanding.stats.summary())
        elif command == "state":
            _set_fields(engine.source, rest, engine)
        elif command == "flight":
            _set_flight(engine, rest)
        else:
            console.print(f"[red]Unknown command /{command}. Try /help.[/red]")


def _who_is_on(engine, mhz: float) -> None:
    """Report who would answer on a frequency, without tuning it."""
    state = engine.state
    if not state.has_position:
        console.print("[dim]No aircraft position, so nobody can be resolved.[/dim]")
        return
    station = engine.navdb.resolve_station(
        mhz, state.latitude, state.longitude, state.altitude_ft
    )
    if station is None:
        console.print(f"[dim]Nobody is on {mhz:.3f} here.[/dim]")
    else:
        console.print(
            f"[dim]{mhz:.3f} would be {station.callsign} "
            f"({station.ident}, {station.distance_nm:.0f} NM).[/dim]"
        )


def _show_frequencies(engine, ident: str) -> None:
    db = engine.navdb
    if ident:
        airport = db.airport(ident)
        if airport is None:
            console.print(f"[red]No airport matching {ident!r}.[/red]")
            return
        stations = db.stations(airport.ident)
    else:
        state = engine.state
        if not state.has_position:
            console.print("[dim]No aircraft position available.[/dim]")
            return
        stations = db.all_stations_near(state.latitude, state.longitude, max_nm=40)

    table = Table(show_header=True, header_style="bold")
    table.add_column("Freq", justify="right")
    table.add_column("Station")
    table.add_column("Airport")
    table.add_column("NM", justify="right")
    for station in stations[:40]:
        table.add_row(f"{station.mhz:.3f}", station.callsign, station.ident,
                      f"{station.distance_nm:.0f}" if station.distance_nm else "")
    console.print(table)


def _show_position(engine) -> None:
    state = engine.state
    session = engine.session
    db = engine.navdb
    nearest = (
        db.nearest_airport(state.latitude, state.longitude, max_nm=100)
        if state.has_position else None
    )
    lines = [
        f"position   {state.latitude:.4f}, {state.longitude:.4f}",
        f"altitude   {state.altitude_ft:,.0f} ft"
        + (" (on the ground)" if state.on_ground else ""),
        f"heading    {state.heading_true:.0f}   "
        f"ground speed {state.ground_speed_kt:.0f} kt",
        f"COM1       {state.com1_active:.3f}",
        f"squawk     {state.transponder_code}",
    ]
    if nearest:
        lines.append(
            f"nearest    {nearest.ident} {nearest.name} "
            f"({state.distance_to(nearest.lat, nearest.lon):.1f} NM)"
        )
    if session:
        lines.append(f"phase      {session.phase.value}")
        if session.pending:
            lines.append(f"awaiting readback of {session.pending.kind}: "
                         f"{session.pending.values}")
    console.print(Panel("\n".join(lines), title="Aircraft"))


