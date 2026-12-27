from __future__ import annotations

import time
from pathlib import Path

from .common import (
    POSITION_SUFFIX,
    Config,
    NavDB,
    Panel,
    Table,
    _print_event,
    channel_name,
    console,
    log_dir,
)


def _cli():
    import meridianatc.cli as c
    return c

def cmd_controllers(args) -> int:
    """The game controllers, or the report a user attaches to an issue."""
    import json

    from ..audio import controllers as ctl

    if getattr(args, "probe", None):
        # One SDL configuration, in this fresh process; the report runs one
        # of these per hint because SDL reads its hints only once.
        result = ctl.probe(args.probe)
        text = json.dumps(result)
        if getattr(args, "out", None):
            Path(args.out).write_text(text, encoding="utf-8")
        else:
            print(text)
        return 0

    if getattr(args, "report", False):
        seconds = float(getattr(args, "seconds", 10.0) or 10.0)

        def prompt():
            console.print(f"[bold]Press every button on your controllers now, "
                          f"for {seconds:g} seconds.[/bold]")

        path = ctl.write_report(seconds=seconds, on_capture=prompt)
        console.print(f"Controller report written to {path}")
        console.print("[dim]Attach this file to your GitHub issue.[/dim]")
        return 0

    found, reason = ctl.shared().list(rescan=True)
    table = Table(title="Controllers (for joystick push-to-talk)")
    for column in ("Id", "Name", "Buttons", "Index"):
        table.add_column(column)
    for c in found:
        table.add_row(c.id, c.name, str(c.buttons), str(c.index))
    console.print(table)
    if not found:
        console.print(f"[dim]{_controllers_why(reason)}[/dim]")
    return 0


def _controllers_why(reason: str) -> str:
    """Why no controller is listed, without telling anybody to type pip."""
    from ..audio import controllers as ctl
    from ..paths import FROZEN

    if reason == ctl.MISSING:
        if FROZEN:
            return ("Joystick support is missing from this installation. "
                    "Please report it.")
        return ("This checkout has no pygame-ce, which joystick "
                "push-to-talk reads controllers through "
                "(requirements-optional.txt).")
    if reason and reason != ctl.NONE:
        return f"Controllers could not be read: {reason}"
    return "No game controllers detected. Plug one in."


def _frequencies_from_sim(ident: str, config: Config) -> int:
    """Replace an airport's published frequencies with the simulator's.

    Returns 0 when the table that follows should be printed, and a failure code
    when there is nothing to print because nothing was read.
    """
    from ..integrations.facilities import SimFacilities, find_simconnect
    from ..navdata.localdata import replace_airport

    if config.sim.simulator == "xplane":
        from ..integrations.xpground import XPlaneGround

        xp_ground = XPlaneGround()
        if not xp_ground.available:
            console.print("No X-Plane apt.dat found; keeping published frequencies.")
            return 1
        found = xp_ground.frequencies(ident)
        if not found:
            console.print(f"[yellow]X-Plane apt.dat has no frequencies for "
                          f"{ident.upper()}.[/yellow] Keeping what is published.")
            return 1
        added, gone = replace_airport(ident, found)
        console.print(
            f"[green]{ident.upper()}: imported {len(found)} frequencies from X-Plane apt.dat[/green] "
            f"(+{added} / -{gone})."
        )
        return 0
    library = find_simconnect(config.sim.simconnect_dll)
    if library is None:
        console.print(
            "[red]No SimConnect library that can answer facility "
            "questions.[/red]\n"
            "It comes with the MSFS SDK. Install that, or name yours in "
            "config.yaml as [bold]sim.simconnect_dll[/bold]."
        )
        return 1

    facilities = SimFacilities(dll_path=config.sim.simconnect_dll)
    if not facilities.open():
        console.print("[red]Could not reach the simulator.[/red] "
                      "Is it running?")
        return 1
    try:
        found = facilities.frequencies(ident)
        if not found:
            console.print(f"[yellow]The simulator has no frequencies for "
                          f"{ident.upper()}.[/yellow] Keeping what is "
                          f"published.")
            return 1
        added, gone = replace_airport(ident, found)
    finally:
        facilities.close()

    if not added:
        console.print(f"[red]No airport {ident.upper()} in the database.[/red]")
        return 1
    console.print(f"[green]{ident.upper()}: {added} frequencies from the "
                  f"simulator, replacing {gone}.[/green]")
    return 0


def cmd_freq(args) -> int:
    if getattr(args, "audit", False):
        return _audit_frequencies(fix=getattr(args, "fix", False))
    if not args.airport:
        console.print("[red]Name an airport, or pass --audit.[/red]")
        return 1
    if getattr(args, "add", None):
        return _add_frequency(args)
    if getattr(args, "restore", False):
        from ..navdata.localdata import restore_published

        restored = restore_published(args.airport)
        if restored is None:
            console.print(f"[yellow]{args.airport.upper()}: published frequencies cannot be "
                          f"restored without an archive; simulator frequencies kept.[/yellow]")
            return 1
        back, removed = restored
        if not back and not removed:
            console.print(f"[yellow]{args.airport.upper()}: nothing to restore.[/yellow]")
            return 1
        if back:
            console.print(f"[green]{args.airport.upper()}: {back} published "
                          f"frequencies restored.[/green]")
        else:
            label = "frequency" if removed == 1 else "frequencies"
            console.print(f"[green]{args.airport.upper()}: {removed} simulator "
                          f"{label} removed; no published frequencies to restore.[/green]")
    elif getattr(args, "from_sim", False):
        code = _frequencies_from_sim(args.airport, _cli().Config.load(args.config))
        if code:
            return code

    db = _cli().NavDB()
    airport = db.airport(args.airport)
    if airport is None:
        if db.fir(args.airport) is not None:
            return _fir_frequencies(db, args.airport)
        console.print(f"[red]No airport or FIR matching {args.airport!r}.[/red]")
        return 1

    console.print(Panel(
        f"[bold]{airport.name}[/bold]\n"
        f"{airport.ident}  spoken as \"{airport.spoken}\"  "
        f"elevation {airport.elev_ft:.0f} ft  "
        f"{'FAA' if airport.dialect == 'faa' else 'ICAO'} phraseology",
        title=airport.ident,
    ))

    table = Table(show_header=True, header_style="bold")
    table.add_column("Position")
    table.add_column("Frequency", justify="right")
    table.add_column("On an 8.33 radio", justify="right", style="dim")
    table.add_column("Called")
    table.add_column("Published as", style="dim")
    order = ["ATIS", "AWOS", "DEL", "GND", "TWR", "DEP", "APP", "CTR", "CTAF", "INFO"]
    stations = sorted(
        db.stations(airport.ident),
        key=lambda s: (order.index(s.position) if s.position in order else 99,
                       s.priority, s.mhz),
    )
    for station in stations:
        shown = channel_name(station.mhz)
        table.add_row(
            POSITION_SUFFIX.get(station.position, station.position),
            f"{station.mhz:.3f}",
            f"{shown:.3f}" if abs(shown - station.mhz) > 1e-6 else "",
            station.callsign,
            station.description,
        )
    console.print(table)

    runways = db.runways(airport.ident)
    if runways:
        table = Table(title="Runways", show_header=True, header_style="bold")
        table.add_column("Runway")
        table.add_column("Length", justify="right")
        table.add_column("Surface")
        for rw in runways:
            table.add_row(f"{rw.le_ident}/{rw.he_ident}",
                          f"{rw.length_ft:,.0f} ft", rw.surface or "?")
        console.print(table)
    return 0


def _add_frequency(args) -> int:
    """Write down a frequency the published data does not have."""
    from ..navdata.localdata import Rejected, add_frequency

    position, raw = args.add[0], args.add[1]
    try:
        mhz = float(raw)
    except ValueError:
        console.print(f"[red]{raw!r} is not a frequency.[/red]")
        return 1
    try:
        line = add_frequency(args.airport, position, mhz,
                             name=args.name or "", description=args.note or "")
    except Rejected as why:
        console.print(f"[red]{why}[/red]")
        return 1
    console.print(f"[green]Added[/green] {line}")
    return 0


def _fir_frequencies(db: NavDB, name: str) -> int:
    """``freq <FIR>``: who works a FIR, at which levels, on what, and from
    which source -- a borrowed or invented frequency says so."""
    fir = db.fir(name)
    console.print(Panel(
        f"[bold]{fir.get('name') or fir['id']}[/bold]\n"
        f"{fir['id']}  spoken as \"{fir.get('spoken') or fir['id']}\"  "
        f"{'oceanic' if fir.get('oceanic') else 'domestic'}"
        + ("" if fir.get("named") else "  (no callsign in VATSpy.dat)"),
        title=fir["id"],
    ))
    table = Table(show_header=True, header_style="bold")
    table.add_column("Called")
    table.add_column("Frequency", justify="right")
    table.add_column("Levels")
    table.add_column("Kind")
    table.add_column("Source", style="dim", overflow="fold")

    def level(feet: float, top: bool) -> str:
        if (top and feet >= 99900.0) or (not top and feet <= 0.0):
            return ""
        return f"FL{int(round(feet / 100.0)):03d}"

    for sector in db.enroute.sectors_of(name):
        if sector.frequencies:
            shown = " ".join(f"{f:.3f}" for f in sector.frequencies)
        elif sector.hf_khz:
            shown = "HF " + " ".join(str(k) for k in sector.hf_khz)
        else:
            shown = "-"
        floor, ceiling = level(sector.floor_ft, False), level(sector.ceiling_ft, True)
        levels = (f"{floor or 'SFC'}-{ceiling or 'UNL'}"
                  if floor or ceiling else "all")
        source = ("invented: report the real one" if sector.invented
                  else sector.frequency_source
                  or "no HF row in fir_frequencies.csv")
        # The document and where it was read; the file's notes after the
        # address are for whoever keeps it.
        document, _, address = source.partition("http")
        if address:
            source = f"{document.strip()} http{address.split()[0]}"
        table.add_row(sector.facility, shown, levels, sector.kind, source)
    console.print(table)
    return 0


def _audit_frequencies(fix: bool = False) -> int:
    """Check the whole frequency table against what a radio can do."""
    import sqlite3

    from ..navdata.audit import audit, summarise
    from ..navdata.build import DB_PATH
    from ..navdata.localdata import snap_in_place
    from ..paths import command_hint

    db_path = Path(DB_PATH)
    if not db_path.exists():
        console.print(
            f"[red]Nav database missing at {db_path}. "
            f"Run: {command_hint('setup')}[/red]"
        )
        return 1

    if fix:
        moved = snap_in_place()
        console.print(f"[green]{moved}[/green] frequencies moved onto a "
                      f"selectable channel.")

    conn = sqlite3.connect(f"{db_path.resolve().as_uri()}?mode=ro", uri=True)
    conn.row_factory = sqlite3.Row
    try:
        report = audit(conn, deep=True)
    finally:
        conn.close()

    for line in summarise(report):
        console.print(line)
    if report.errors:
        console.print(f"\n[yellow]{len(report.errors)} of these cannot be "
                      f"tuned at all. Run with --fix to put them back on the "
                      f"grid.[/yellow]")
    # And how much VFR data there is to work with, file by file.
    from ..navdata.audit import summarise_coverage, vfr_coverage

    console.print("")
    for line in summarise_coverage(vfr_coverage(_cli().NavDB())):
        console.print(line)
    # And the approach areas: which fields are handed over by distance.
    from ..navdata.audit import approach_coverage, summarise_approaches

    console.print("")
    for line in summarise_approaches(approach_coverage(_cli().NavDB())):
        console.print(line)
    # And the FIRs: which are worked on a frequency borrowed or invented.
    from ..navdata.audit import summarise_firs

    console.print("")
    for line in summarise_firs(_cli().NavDB()):
        console.print(line)
    return 0


def cmd_simbrief(args) -> int:
    """Show the latest SimBrief plan, and optionally keep it."""
    from ..integrations.simbrief import SimBriefError, fetch

    config = _cli().Config.load(args.config)
    user = args.user or config.simbrief.username
    if not user:
        console.print("[red]Give a SimBrief username, or set "
                      "simbrief.username in config.yaml.[/red]")
        return 1
    try:
        plan = fetch(user)
    except SimBriefError as why:
        console.print(f"[red]{why}[/red]")
        return 1

    table = Table(show_header=False, box=None)
    for label, value in (
        ("Callsign", plan.callsign),
        ("Aircraft", f"{plan.aircraft_type} {plan.registration}".strip()),
        ("From", plan.origin),
        ("To", plan.destination),
        ("Alternate", plan.alternate),
        ("Cruise", f"{plan.cruise_altitude_ft:,} ft"
                   if plan.cruise_altitude_ft else ""),
        ("Planned runway", plan.planned_runway),
        ("Route", plan.route),
    ):
        if value:
            table.add_row(f"[dim]{label}[/dim]", str(value))
    console.print(Panel(table, title=f"SimBrief · {user}"))

    if args.save:
        config.simbrief.username = user
        config.flight.callsign = plan.callsign or config.flight.callsign
        config.flight.aircraft_type = (plan.aircraft_type
                                       or config.flight.aircraft_type)
        config.flight.departure = plan.origin
        config.flight.destination = plan.destination
        if plan.cruise_altitude_ft:
            config.flight.cruise_altitude_ft = plan.cruise_altitude_ft
        config.save(args.config)
        console.print(f"[green]Saved to {args.config}.[/green]")
    return 0


def cmd_traffic(args) -> int:
    """The traffic, checked outside a flight. ``--live --dry-run`` runs the
    live traffic round a field with no simulator and says what would be
    drawn (integrations/live_dry.py)."""

    if not args.live:
        console.print("[yellow]--live is the one check there is: the live "
                      "traffic, against the simulator or (--dry-run) "
                      "without it.[/yellow]")
        return 2
    if not args.dry_run:
        return _traffic_against_the_simulator(args)
    if not args.airport:
        console.print("[yellow]--dry-run needs --airport, the field to look "
                      "round.[/yellow]")
        return 2
    from ..integrations.live_dry import default_log_path, dry_run

    config = _cli().Config.load(args.config)
    path = default_log_path()
    dry_run(config, _cli().NavDB(), args.airport, args.minutes * 60.0,
            out=console.print, log_path=path)
    console.print(f"written to {path}")
    return 0


def _traffic_against_the_simulator(args) -> int:
    """The live traffic in the running simulator, checked against the
    real aeroplanes: every 10 s, each one drawn, how far the simulator has
    it from where it was asked to draw it, and how far it is behind the
    real one (30 s of flight by design). The live traffic is switched on
    for this run only; config.yaml is not written."""
    import json as _json
    from datetime import datetime

    from ..engine import Engine
    from ..navdata.build import haversine_nm
    from ..paths import data_root

    config = _cli().Config.load(args.config)
    _cli().logs.configure(config)
    config.traffic.live.enabled = True
    if config.traffic.source == "auto":
        config.traffic.source = "meridianatc"
    engine = Engine(config, _cli().NavDB(), _print_event)
    engine.start(connect_sim=True)
    path = (data_root() / "logs" / "live_check"
            / f"{datetime.now().strftime('%Y%m%d-%H%M%S')}.jsonl")
    path.parent.mkdir(parents=True, exist_ok=True)
    started = time.monotonic()
    try:
        with open(path, "a", encoding="utf-8") as handle:
            while time.monotonic() - started < args.minutes * 60.0:
                time.sleep(10.0)
                rows = []
                for flight in list(engine.traffic.flights):
                    if flight.source != "live" or flight.done:
                        continue
                    read = engine.simtraffic.read_position(flight.written)
                    lead = flight.lead_at
                    rows.append({
                        "callsign": flight.written, "phase": flight.phase,
                        "asked": [round(flight.latitude, 5),
                                  round(flight.longitude, 5),
                                  round(flight.altitude_ft)],
                        "drawn": ([round(v, 5) for v in read[:2]]
                                  + [round(read[2])]) if read else None,
                        "drawn_off_m": (round(haversine_nm(
                            read[0], read[1], flight.latitude,
                            flight.longitude) * 1852.0) if read else None),
                        "behind_real_nm": (round(haversine_nm(
                            lead[0], lead[1], flight.latitude,
                            flight.longitude), 2) if lead else None)})
                state = engine.live_feed.state if engine.live_feed else None
                console.print(f"[bold]{len(rows)} live[/bold], feed "
                              f"{state.status if state else 'off'} "
                              f"{state.source if state else ''}")
                for r in rows:
                    console.print(
                        f"  {r['callsign']:<9} {r['phase']:<9} drawn "
                        f"{'not yet' if r['drawn_off_m'] is None else str(r['drawn_off_m']) + ' m off'}"
                        f", {'?' if r['behind_real_nm'] is None else r['behind_real_nm']} nm behind the real one")
                handle.write(_json.dumps({"t": round(time.monotonic() - started),
                                          "aircraft": rows}) + "\n")
                handle.flush()
    except KeyboardInterrupt:
        console.print()
    finally:
        engine.stop()
    console.print(f"written to {path}")
    return 0


def cmd_gsx(args) -> int:
    """Say what the ground handling is doing, and how it is being read."""
    from ..integrations.gsx import LVARS, interpret
    from ..integrations.lvars import open_bridge

    config = _cli().Config.load(args.config)
    if not config.gsx.enabled:
        console.print("[yellow]Ground handling is switched off in the "
                      "config (gsx.enabled).[/yellow]")
        return 0

    bridge = open_bridge(config.gsx.bridge, config.gsx.lvar_file, None,
                         client=config.gsx.client,
                         dll_path=config.sim.simconnect_dll)
    if not bridge.available:
        console.print(Panel(
            f"No bridge to the simulator's local variables"
            f"{': ' + bridge.trouble if bridge.trouble else ''}.\n\n"
            "GSX publishes what it is doing in [bold]L:[/bold] variables, "
            "which plain SimConnect cannot read. Either install the "
            "MobiFlight WASM module, or point [bold]gsx.lvar_file[/bold] at a "
            "JSON file of variable names to numbers that something else "
            "writes.\n\n"
            "Without one, the controller still notices a pushback from the "
            "aeroplane's own movement, which works with any ground handling "
            "add-on, and an approved push is started through the simulator's "
            "own pushback instead of through GSX's menu.",
            title="Ground handling"))
        _report_tug(config, None)
        return 0

    # Asking is not the same as knowing. A variable read through the
    # MobiFlight channel arrives as a message some milliseconds later, so a
    # read taken the instant after the subscription returns nothing at all --
    # which looks exactly like a stand where nothing is happening.
    values = bridge.read(LVARS)
    deadline = time.monotonic() + 2.0
    while time.monotonic() < deadline and not values:
        time.sleep(0.1)
        values = bridge.read(LVARS)

    if not values:
        console.print(Panel(
            f"{bridge.name} is connected and nothing is publishing the GSX "
            f"variables.\n\nEither GSX is not running, or the module cannot "
            f"see it. The controller still notices a pushback from the "
            f"aeroplane's own movement.",
            title="Ground handling"))
        _report_tug(config, bridge)
        if hasattr(bridge, "close"):
            bridge.close()
        return 0

    state = interpret(values, source=bridge.name)
    console.print(Panel(state.describe(), title="Ground handling"))
    if not state.running:
        console.print("[yellow]GSX itself is not running: its variables read "
                      "back, and its scripts have not started.[/yellow]")
    if not state.can_taxi:
        console.print(f"[yellow]Cannot taxi: {state.why_not()}.[/yellow]")
    _report_tug(config, bridge)
    bridge.close()
    return 0


def _report_tug(config, bridge) -> None:
    """How an approved push would actually be started, and whether it could.

    Worth printing whichever way the read went. "GSX does nothing when I ask
    for a push" has four possible causes -- the setting, a bridge that can
    only read, a GSX that is not running, and a stand with no push on its
    menu -- and only one of them is visible from the aeroplane.
    """
    from ..integrations.gsx import SERVICES, menu_file, pushback_choice, read_menu

    if not config.gsx.control:
        console.print("[yellow]Calling the tug is switched off "
                      "(gsx.control).[/yellow]")
        return
    if bridge is None or not getattr(bridge, "can_write", False):
        console.print("Push-back: the simulator's own pushback. GSX starts "
                      "with it where it is set to take the default pushback "
                      "over.")
        return
    path = menu_file()
    if path is None:
        console.print("Push-back: the simulator's own pushback. GSX has not "
                      "written a menu file, so it is either not installed or "
                      "has not run yet.")
        return
    entries = read_menu(path)
    choice = pushback_choice(entries)
    if choice < 0:
        console.print(f"Push-back: through the GSX menu ({path}). Its last "
                      "menu had no pushback entry on it, which is normal "
                      "away from a stand.")
        return
    console.print(f"Push-back: through the GSX menu ({path}), entry "
                  f"{choice} -- {entries[choice]!r}.")
    if config.gsx.voice:
        console.print("Out loud: " + ", ".join(
            f'"ground crew, request {name.replace("_", " ")}"'
            for name in ("pushback", "boarding", "refuel")) + ", and the rest "
            f"of {len(SERVICES)} services.")



def cmd_online(args) -> int:
    """Who is on VATSIM or IVAO right now, and which of them you would hear.

    Worth running before a flight: it is the list of frequencies this program
    will stay off, and the reason it will.
    """
    from ..integrations.network import PROVIDERS, OnlineNetwork

    config = _cli().Config.load(args.config)
    provider = (args.provider or config.network.provider or "none").lower()
    if provider not in PROVIDERS:
        console.print(
            f"[yellow]No network selected.[/yellow] Set [bold]network.provider"
            f"[/bold] to one of: {', '.join(sorted(PROVIDERS))}.")
        return 1

    online = OnlineNetwork(provider, config.network.refresh_s)
    console.print(f"Reading {provider}...")
    controllers = online.refresh()
    if online.error:
        console.print(f"[red]{online.error}[/red]")
        return 1
    if not controllers:
        console.print("[yellow]Nobody is online.[/yellow]")
        return 0

    wanted = (args.airport or "").upper()
    if wanted:
        controllers = [c for c in controllers if c.ident == wanted]
        if not controllers:
            console.print(f"[yellow]Nobody online at {wanted}.[/yellow]")
            return 0

    table = Table(box=None, pad_edge=False)
    for column in ("callsign", "position", "frequency", "who", "ATIS"):
        table.add_column(column, overflow="fold")
    for controller in sorted(controllers,
                             key=lambda c: (c.ident, c.position, c.mhz)):
        table.add_row(
            controller.callsign, controller.position,
            f"{controller.mhz:.3f}", controller.name or "-",
            (controller.atis_letter or "yes") if controller.atis else "",
        )
    console.print(table)
    console.print(f"[dim]{len(controllers)} online on {provider}.[/dim]")
    return 0


def _checklist_row(row: dict) -> str:
    """One of the first officer's checklist rows, as a sentence: what
    happened, to which item, and the figures behind an objection."""
    event = str(row.get("event", ""))
    parts = [event]
    if row.get("item"):
        parts.append(str(row["item"]))
    if event == "objected" and "var" in row:
        parts.append(f"{row['var']} is {row.get('actual')}, wanted "
                     f"{row.get('expected')}"
                     + (" (read again)" if row.get("fresh") else ""))
    if event == "mismatch":
        # What a study-level add-on's file is built from: send these.
        parts.append(f"{row.get('var')} read {row.get('read')}, answered "
                     f"{', '.join(map(str, row.get('answer') or []))}"
                     f" -- {row.get('title') or 'no title'}")
    if event == "complete":
        n = len(row.get("open") or [])
        parts.append(f"{n} open" if n else "nothing open")
    if row.get("answers"):
        parts.append("heard " + ", ".join(map(str, row["answers"])))
    if row.get("why"):
        parts.append(str(row["why"]))
    return ": ".join(p for p in parts[:2] if p) + "".join(
        f"; {p}" for p in parts[2:])


def _enroute_reason(row: dict) -> str:
    """One en-route decision row as the ``read as`` column of ``logs radio``."""
    parts = []
    if row.get("from_sector") and row.get("sector"):
        # The sector at the handoff: the one left and the one entered.
        parts.append(f"{row['from_sector']} -> {row['sector']}")
    if row.get("reason"):
        parts.append(str(row["reason"]))
    if row.get("minutes") is not None:
        parts.append(f"{row['minutes']} min before the line"
                     if row.get("event") == "offered"
                     else f"in {row['minutes']} min")
    if row.get("frequency"):
        parts.append(f"{float(row['frequency']):.3f}")
    if row.get("invented"):
        parts.append("invented")
    if row.get("late"):
        parts.append("late")
    if row.get("said"):
        parts.append(f"said {row['said']}")
    if row.get("heard_ft"):
        parts.append(f"heard {row['heard_ft']} ft, Mode C {row.get('mode_c_ft')}")
    if row.get("source") and row.get("source") != "invented":
        parts.append(str(row["source"]))
    return ", ".join(parts)


def _route_reason(row: dict) -> str:
    """The route row's own facts, in a line."""
    if row.get("event") == "leg":
        bits = [f"{row.get('to_go_nm', '?')} nm to go",
                f"{row.get('cross_track_nm', 0)} nm off"]
        if row.get("via"):
            bits.insert(0, str(row["via"]))
        return ", ".join(bits)
    if row.get("event") == "loaded":
        bits = [f"{row.get('fixes', 0)} fixes"]
        for key in ("sid", "star", "approach"):
            if row.get(key):
                bits.append(f"{key} {row[key]}")
        if row.get("toc") or row.get("tod"):
            bits.append(f"TOC {row.get('toc') or '-'} TOD {row.get('tod') or '-'}")
        bits += list(row.get("notes") or [])
        return ", ".join(bits)
    if row.get("event") not in (None, "none"):
        # The en route's amendments (atc/routing.py): what was given or seen.
        bits = [str(row["event"])]
        for key, label in (("fix", "fix"), ("saves_nm", "saves nm"),
                           ("to_ft", "to ft"), ("side", "side"),
                           ("degrees", "degrees"), ("rejoin", "rejoin at"),
                           ("cross_track_nm", "nm off")):
            if row.get(key) not in (None, ""):
                bits.append(f"{label} {row[key]}")
        return ", ".join(bits)
    return str(row.get("why") or "")


def cmd_logs(args) -> int:
    """Read the logs back: the application log, or the radio transcript.

    The transcript is the one worth having. It holds every transmission with
    the reading the parser gave it, so "it heard me wrong" becomes a question
    with an answer -- which intent it chose, how sure it was, and which
    numbers it took out of the sentence.

    What is stored is the spoken form, because that is what was said and what
    the parser was given; what is printed is the written one, for the same
    reason the panel shows it that way. The record keeps the evidence and the
    reader gets the strip.
    """
    import json

    from ..atc.written import as_written

    config = _cli().Config.load(args.config)
    directory = Path(config.logging.directory) if config.logging.directory \
        else log_dir()

    if args.what == "radio":
        path = directory / "radio.jsonl"
        if not path.exists():
            console.print(f"[yellow]No radio transcript at {path}.[/yellow]")
            return 1
        rows = _tail_json(path, args.lines)
        table = Table(box=None, pad_edge=False)
        for column in ("time", "kind", "who", "said", "read as"):
            table.add_column(column, overflow="fold")
        for row in rows:
            if args.language and row.get("language") != args.language:
                continue
            # The reasoning rows have their own view, ``logs arrival`` --
            # except where a taxi came from, which is a question about what
            # was just said on this frequency: the simulator's taxiways, or
            # the invented route and why.
            if row.get("kind") == "decision" and str(
                    row.get("what", "")).startswith("enroute"):
                # And the en-route sectors: entered, a boundary ahead, a
                # handoff offered, skipped or said again, a check-in -- each
                # with why, because "it never handed me on" has an answer.
                who = (f"{row['station']} -> {row['to']}"
                       if row.get("station") and row.get("to")
                       else str(row.get("to") or row.get("sector")
                                or row.get("station") or ""))
                table.add_row(str(row.get("time", ""))[-8:], "sector", who,
                              str(row.get("event") or row.get("what", "")),
                              _enroute_reason(row))
                continue
            if row.get("kind") == "decision" and row.get("what") in (
                    "airport", "runway_renamed"):
                # Where a field's runways came from -- the simulator, kept
                # from it, or the database -- and what the simulator's
                # disagree with the database on: why "26" and not "25".
                if row.get("what") == "airport":
                    differ = ", ".join(
                        f"{k} {row[k]}" for k in ("renamed", "sim_only",
                                                  "db_only",
                                                  "threshold_moved_m")
                        if row.get(k))
                    table.add_row(str(row.get("time", ""))[-8:], "runways",
                                  str(row.get("airport", "")),
                                  str(row.get("runways_from", "")),
                                  differ or " ".join(row.get("ends") or []))
                else:
                    table.add_row(str(row.get("time", ""))[-8:], "runways",
                                  str(row.get("airport", "")),
                                  f"{row.get('heard')} is {row.get('current')}",
                                  str(row.get("why", "")))
                continue
            if row.get("kind") == "decision" and row.get("what") in (
                    "live_feed", "live_traffic", "blend"):
                # The live traffic: the feed's state, each real aeroplane's
                # first appearance and its source, what our tower did with
                # it, and the mix of real and invented.
                what = str(row.get("event") or row.get("what", ""))
                who = str(row.get("callsign") or row.get("source")
                          or row.get("airport") or "")
                detail = (f"{row.get('type', '')} {row.get('origin', '')}"
                          f"-{row.get('destination', '')} via "
                          f"{row.get('feed', '') or '?'}"
                          if what == "appeared"
                          else str(row.get("why") or row.get("status") or ""))
                table.add_row(str(row.get("time", ""))[-8:], "live", who,
                              what, detail)
                continue
            if row.get("kind") == "decision" and row.get("what") == "route":
                # The filed route: loaded (from where, with what notes), and
                # each new leg flown, so "it thought I was somewhere else"
                # can be read against where the route said the aeroplane was.
                table.add_row(str(row.get("time", ""))[-8:], "route",
                              str(row.get("source") or row.get("event", "")),
                              str(row.get("route") or row.get("leg")
                                  or row.get("why") or ""),
                              _route_reason(row))
                continue
            if row.get("kind") == "decision":
                if row.get("what") != "taxi_route":
                    continue
                table.add_row(
                    str(row.get("time", ""))[-8:], "taxi",
                    str(row.get("airport", "")),
                    ", ".join(row.get("route") or []),
                    f"{row.get('source', '')}: {row['why']}" if row.get("why")
                    else str(row.get("source", "")))
                continue
            # What the machine made of it. For a transmission the pilot made
            # that is the intent and how sure the parser was; for one the
            # controller made it is the instruction it was, which is what the
            # readback will be checked against.
            reading = row.get("intent", "")
            if row.get("confidence") is not None and reading:
                reading = f"{reading} {row['confidence']}"
            if not reading:
                reading = row.get("instruction", "") or ""
            owed = row.get("owed") or []
            if owed:
                reading = f"{reading} owes {', '.join(owed)}".strip()
            if row.get("unprompted"):
                reading = f"{reading} (unprompted: {row.get('why', '')})".strip()
            table.add_row(
                str(row.get("time", ""))[-8:],
                str(row.get("kind", "")),
                str(row.get("station") or row.get("speaker") or ""),
                as_written(str(row.get("text", "")),
                           figures=config.ui.numerals),
                reading,
            )
        console.print(table)
        return 0

    if args.what == "arrival":
        path = directory / "radio.jsonl"
        if not path.exists():
            console.print(f"[yellow]No radio transcript at {path}.[/yellow]")
            return 1
        table = Table(box=None, pad_edge=False)
        for column in ("time", "what", "detail"):
            table.add_column(column, overflow="fold")
        for row in _tail_json(path, max(args.lines, 200)):
            if row.get("kind") == "decision":
                detail = ", ".join(
                    f"{key}={value}" for key, value in row.items()
                    if key not in ("at", "time", "session", "kind", "what")
                    and value not in (None, "", []))
                table.add_row(str(row.get("time", ""))[-8:],
                              str(row.get("what", "")), detail)
            elif row.get("kind") == "atc" and row.get("unprompted"):
                table.add_row(str(row.get("time", ""))[-8:],
                              f"said ({row.get('why', '')})",
                              as_written(str(row.get("text", "")),
                                         figures=config.ui.numerals))
        console.print(table)
        return 0

    if args.what == "crew":
        path = directory / "crew.jsonl"
        if not path.exists():
            console.print(f"[yellow]Nothing from the cabin at {path}.[/yellow]")
            return 1
        table = Table(box=None, pad_edge=False)
        for column in ("time", "what", "cue", "said", "why"):
            table.add_column(column, overflow="fold")
        for row in _tail_json(path, args.lines):
            # The reason is the column worth having, and it is the one that
            # exists whether or not anything was said: a cue that was refused
            # names the switch, a line that was dropped names the flight, and
            # a line that was played names the voice and how loud it was.
            why = str(row.get("why", ""))
            if not why and row.get("said"):
                why = (f"{row.get('seconds', '?')}s, peak "
                       f"{row.get('peak', '?')}, {row.get('voice', '')}").strip(", ")
            if row.get("kind") == "player":
                why = (f"wrote {row.get('wrote', 0):,} of "
                       f"{row.get('expected', 0):,} to {row.get('device')}"
                       + (f" -- {row['error']}" if row.get("error") else ""))
            if row.get("kind") == "music":
                why = why or f"{row.get('rate', '')} Hz"
            if row.get("kind") == "applause" and "fpm" in row:
                why = f"{row['fpm']} fpm: {why}"
            if row.get("kind") == "flight":
                # The header row of a flight: which voices were cast and
                # which switches were on. It is the first thing worth knowing
                # about any of the rows underneath it.
                settings = row.get("settings") or {}
                off = [name for name, on in settings.items() if on is False]
                why = (f"{row.get('language', '')}, "
                       f"{row.get('copilot') or 'cast from the aeroplane'} / "
                       f"{row.get('cabin') or 'cast from the aeroplane'}"
                       + (f"; off: {', '.join(off)}" if off else
                          "; everything on"))
            if row.get("kind") == "checklist":
                why = _checklist_row(row)
            if row.get("kind") == "aircraft_class":
                why = f"{row.get('aircraft_class', '')}: {why}"
            said = row.get("said")
            if said is None:
                said = row.get("playing") if row.get("kind") in (
                    "music", "applause") else \
                    row.get("fired")
            table.add_row(
                str(row.get("time", ""))[-8:],
                str(row.get("kind", "")),
                str(row.get("cue") or row.get("who") or row.get("label")
                    or row.get("checklist") or row.get("callsign") or ""),
                "" if said is None else ("yes" if said else "no"),
                why,
            )
        console.print(table)
        return 0

    if args.what == "where":
        console.print(f"[bold]{directory}[/bold]")
        for path in sorted(directory.glob("*")):
            if path.is_file():
                console.print(f"  {path.name}  "
                              f"[dim]{path.stat().st_size:,} bytes[/dim]")
        return 0

    path = directory / ("meridianatc.jsonl" if args.what == "json"
                        else "meridianatc.log")
    if not path.exists():
        console.print(f"[yellow]No log at {path}.[/yellow]")
        return 1
    if args.what == "json":
        for row in _tail_json(path, args.lines):
            console.print(json.dumps(row, ensure_ascii=False))
        return 0
    with open(path, encoding="utf-8", errors="replace") as handle:
        for line in _tail_lines(handle, args.lines):
            console.print(line.rstrip(), highlight=False)
    return 0


def _tail_lines(handle, count: int) -> list[str]:
    """The last ``count`` lines, without holding the whole file in memory."""
    from collections import deque

    return list(deque(handle, maxlen=max(1, count)))


def _tail_json(path, count: int) -> list[dict]:
    import json
    from collections import deque

    rows: list[dict] = []
    with open(path, encoding="utf-8", errors="replace") as handle:
        for line in deque(handle, maxlen=max(1, count)):
            try:
                rows.append(json.loads(line))
            except ValueError:
                continue
    return rows
