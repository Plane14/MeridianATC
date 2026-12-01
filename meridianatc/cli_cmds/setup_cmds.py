from __future__ import annotations

import sys
import time
from pathlib import Path
import yaml

from .sim_cmds import _controllers_why

from .common import (
    CONFIG_PATH, Config, Console, NavDB, Panel, STYLES, Table,
    __version__, _apply_overrides, _coerce, _port, _print_event,
    _resolve, _set_fields, _set_flight, command_hint, channel_name,
    console, log_dir, logs, POSITION_SUFFIX, VoicesMissing,
)


def _cli():
    import meridianatc.cli as c
    return c

def cmd_setup(args) -> int:
    """Download everything the system needs."""
    from ..audio.voices import download_voices
    from ..navdata.build import build
    from ..navdata.fetch import fetch_all

    console.rule("[bold]Navigation data")
    if args.vatglasses:
        from ..navdata.fetch import VATGLASSES_LICENCE

        console.print("The en-route sectors are the VatGlasses data, under "
                      f"{VATGLASSES_LICENCE}: for non-commercial use only. "
                      "They are downloaded on their own and are not part of "
                      "MeridianATC.")
    fetch_all(force=args.force, vatglasses=args.vatglasses)
    # Only build when there is nothing to build on, or when asked outright.
    #
    # Rebuilding starts by deleting the database, and the database is not only
    # the published data: frequencies read out of the simulator with
    # `freq --from-sim` are written straight into it and nowhere else, so a
    # rebuild silently throws them away. Running setup a second time -- which
    # is a reasonable thing to do, and is what somebody does when they think
    # something is missing -- used to cost a pilot every frequency they had
    # imported.
    from ..navdata.build import DB_PATH

    if args.force or not DB_PATH.exists():
        console.print("Building the nav database...")
        build()
    else:
        console.print(f"[dim]The nav database is already built: {DB_PATH}\n"
                      "Pass --force to build it again. Note that rebuilding "
                      "discards frequencies imported from the simulator.[/dim]")

    console.rule("[bold]Controller voices")
    download_voices("all" if args.all_voices else "core", force=args.force)
    if args.hq:
        config = _cli().Config.load(args.config)
        console.rule("[bold]Cloned voices")
        download_voices("chatterbox", force=args.force,
                        hq_model=config.voice.hq_model)
        # The same as the tick box on the setup screen: the shipped clips go
        # beside any of the pilot's own, and asking for the cloned voices is
        # choosing them.
        from ..audio.voices import VOICE_DIR
        from ..install import shipped_prompts

        added = shipped_prompts(VOICE_DIR)
        if added:
            console.print(f"{len(added)} cloned controllers added "
                          "(see meridianatc/audio/clones/ATTRIBUTION.md)")
        if config.voice.engine != "chatterbox":
            config.voice.engine = "chatterbox"
            config.save(args.config)
            console.print("voice.engine is now chatterbox")

    console.rule("[bold]Speech recognition")
    from ..audio.stt import Recognizer, engine_model

    config = _cli().Config.load(args.config)
    wanted = engine_model(config)
    recognizer = Recognizer(model_size=wanted,
                            languages=list(config.speech.languages) or ["en"],
                            device=config.speech.device,
                            compute_type=config.speech.compute_type)
    console.print(f"Loading Whisper {wanted} (first run downloads it)...")
    recognizer.warm()

    console.rule("[bold]Ready")
    console.print(f"Run [bold]{command_hint()}[/bold] to start the radio.")
    return 0


def cmd_xplane_plugin(args) -> int:
    """Install/remove the optional native renderer, never the state link."""
    from .. import xplane_plugin

    try:
        roots = xplane_plugin.install_roots(args.to)
        if not roots:
            console.print("No X-Plane 12 installs found; pass --to <X-Plane root>.")
            return 1
        source = xplane_plugin.payload(args.source) if args.action == "install" and not args.check else None
        for root in roots:
            if args.check:
                console.print(f"would {args.action}: {xplane_plugin.plugin_directory(root)}")
            elif args.action == "install":
                console.print(f"installed: {xplane_plugin.install(root, source)}")
            else:
                console.print(f"removed plugin (INI/CSL kept): {xplane_plugin.uninstall(root)}")
        console.print("Restart X-Plane. Traffic also needs CSL models; see xplane/README.md.")
        return 0
    except (OSError, ValueError) as exc:
        console.print(str(exc), markup=False)
        return 1


def cmd_doctor(args) -> int:
    """Check that every component is present and working.

    The checks themselves live in :mod:`meridianatc.health`, because the panel
    shows the same report in its own window and a pilot who installed this by
    double-clicking it should not have to open a command prompt to read it.
    This is the terminal's rendering of them and nothing more.
    """
    from ..health import check_all

    config = _cli().Config.load(args.config)
    table = Table(title="MeridianATC status", show_header=True, header_style="bold")
    table.add_column("Component")
    table.add_column("Status")
    table.add_column("Detail")

    colours = {"ok": "green", "warn": "yellow", "error": "red", "off": "dim"}
    words = {"ok": "ok", "warn": "check", "error": "missing", "off": "off"}

    rows = check_all(config)
    for row in rows:
        colour = colours.get(row.status, "yellow")
        detail = row.detail
        if row.fix:
            detail += f"  ->  run: {command_hint('setup')}"
        table.add_row(row.name, f"[{colour}]{words.get(row.status, row.status)}[/{colour}]",
                      detail)

    console.print(table)
    return 0 if not any(row.blocking for row in rows) else 1


def cmd_devices(args) -> int:
    from ..audio.io import JoystickPushToTalk, list_audio_devices

    inputs, outputs = list_audio_devices()
    table = Table(title="Audio devices")
    table.add_column("Kind")
    table.add_column("Index", justify="right")
    table.add_column("Name")
    for index, name in inputs:
        table.add_row("input", str(index), name)
    for index, name in outputs:
        table.add_row("output", str(index), name)
    console.print(table)

    sticks, reason = JoystickPushToTalk.scan()
    if sticks:
        table = Table(title="Controllers (for joystick push-to-talk)")
        table.add_column("Id")
        table.add_column("Name")
        table.add_column("Buttons", justify="right")
        for c in sticks:
            table.add_row(c.id, c.name, str(c.buttons))
        console.print(table)
    else:
        console.print(f"[dim]{_controllers_why(reason)}[/dim]")

    here = {c.name for c in sticks}
    known = [name for name in JoystickPushToTalk.remembered()
             if name not in here]
    if known:
        # A yoke that is switched off, or plugged into a hub that is, looks
        # exactly like a yoke that is not supported. It is not, and this says
        # so by name.
        console.print("[dim]Seen on this computer before, but not connected "
                      "now: " + ", ".join(known) + ".[/dim]")
    return 0


def cmd_atis(args) -> int:
    from ..atc.atis import AtisGenerator
    from ..atc.phraseology import Phraseology
    from ..weather.metar import WeatherProvider, flight_category

    db = _cli().NavDB()
    airport = db.airport(args.airport)
    if airport is None:
        console.print(f"[red]No airport matching {args.airport!r}.[/red]")
        return 1

    provider = WeatherProvider()
    sample = provider.metar(airport.icao or airport.ident)
    generator = AtisGenerator(db, airport, Phraseology(airport.dialect))
    report = generator.issue(sample.weather)

    from ..atc.written import as_written

    console.print(Panel(as_written(report.text),
                        title=f"{airport.ident} information {report.letter}"))
    console.print(f"[dim]source: {sample.source}   "
                  f"{sample.weather.raw or 'no raw observation'}[/dim]")
    console.print(f"[dim]category: {flight_category(sample.weather)}   "
                  f"runways in use: {', '.join(report.landing_runways) or 'n/a'}[/dim]")

    if args.play:
        _speak_once(report.text, airport, "ATIS", db,
                    config=_cli().Config.load(args.config))
    return 0


def cmd_say(args) -> int:
    """Render one transmission, to hear a controller's voice."""
    db = _cli().NavDB()
    airport = db.airport(args.airport) if args.airport else None
    if airport is None:
        console.print("[red]Specify an airport with --airport.[/red]")
        return 1
    try:
        _speak_once(args.text, airport, args.position, db, save=args.save,
                    config=_cli().Config.load(args.config))
    except VoicesMissing as missing:
        # No voice models on disk: the answer is a download, not a
        # traceback -- the panel's own text plus the CLI route to it.
        console.print(f"[yellow]{missing}[/yellow]\n"
                      f"[dim]{missing.where()}[/dim]")
        return 1
    return 0


def _configured_synth(config: Config):
    """The synthesiser a pilot will actually hear: the configured engine and
    delivery, not the bare defaults.

    ``say`` used to build ``Synthesizer()`` and so auditioned the default
    cast whatever ``voice.engine`` said -- with the cloned voices installed,
    the one command for hearing a controller played somebody else.
    """
    from ..audio.imperfections import from_config as imperfections_for
    from ..audio.prosody import from_config as prosody_for
    from ..audio.tone import from_config as tone_for
    from ..audio.tts import Synthesizer

    return Synthesizer(
        voice_dir=_resolve(config.voice.voice_dir),
        engine=config.voice.engine,
        prosody_settings=prosody_for(config.delivery.prosody),
        imperfection_settings=imperfections_for(
            config.delivery.imperfections),
        tone_settings=tone_for(config.delivery.tone),
        gpu=config.voice.gpu,
        hq_model=config.voice.hq_model,
        hq_takes=config.voice.hq_takes,
    )


def _speak_once(text: str, airport, position: str, db: NavDB,
                save: str | None = None, config: Config | None = None) -> None:
    from ..audio.io import RadioPlayer

    station = db.station_for(airport.ident, position)
    facility = station.facility if station else airport.spoken
    synth = _configured_synth(config or Config())
    console.print(f"[dim]synthesising as {facility} {position}...[/dim]")
    transmission = synth.speak(text, facility, position, airport.ident)
    console.print(f"[dim]voice: {transmission.voice_key}  "
                  f"{transmission.duration_s:.1f}s[/dim]")

    if save:
        import soundfile as sf

        sf.write(save, transmission.audio, transmission.sample_rate)
        console.print(f"Written to {save}")
        return

    player = RadioPlayer()
    player.play(transmission.audio, transmission.sample_rate)
    player.wait_until_idle(timeout=transmission.duration_s + 5)
    player.stop()


def cmd_sound_test(args) -> int:
    """Play a real controller transmission, to prove the audio path works."""
    import numpy as np
    import sounddevice as sd

    from ..audio.io import RadioPlayer

    config = _cli().Config.load(args.config)
    device = config.audio.output_device

    try:
        info = sd.query_devices(device=device, kind="output")
        console.print(
            f"Output device: [bold]{info['name']}[/bold] "
            f"({info['max_output_channels']} channels, "
            f"{info['default_samplerate']:.0f} Hz default)"
        )
    except Exception as exc:
        console.print(f"[red]Cannot open an output device: {exc}[/red]")
        console.print(f"Run [bold]{command_hint('devices')}[/bold] and set "
                      "audio.output_device in config.yaml.")
        return 1

    console.print("[dim]Check this is the device you are actually listening to.[/dim]\n")

    player = RadioPlayer(device=device, volume=config.audio.volume)

    console.print("1/3  a one-second tone...")
    rate = 22050
    t = np.arange(rate) / rate
    tone = (0.2 * np.sin(2 * np.pi * 440 * t)).astype(np.float32)
    player.play(tone, rate)
    player.wait_until_idle(timeout=8)

    console.print("2/3  a controller transmission...")
    try:
        db = _cli().NavDB()
        airport = db.airport(args.airport)
        if airport is None:
            airport = db.airport("KJFK")
        station = db.station_for(airport.ident, "TWR")
        from ..atc.phraseology import Aircraft, Phraseology, Weather
        from ..atc.speech import parse_callsign

        phrase = Phraseology(airport.dialect)
        aircraft = Aircraft(parse_callsign("DAL1234"))
        runway = db.best_runway(airport.ident, 0, 0)
        text = phrase.cleared_for_takeoff(
            aircraft, runway[0] if runway else "27L",
            Weather(wind_dir=270, wind_kt=10),
            station=station.callsign if station else f"{airport.spoken} Tower",
            abbreviated=False,
        )
        console.print(f"[dim]{text}[/dim]")
        synth = _configured_synth(config)
        facility = station.facility if station else airport.spoken
        transmission = synth.speak(text, facility, "TWR", airport.ident,
                                   radio=config.audio.radio_effects)
        player.play(transmission.audio, transmission.sample_rate)
        player.wait_until_idle(timeout=transmission.duration_s + 10)
    except Exception as exc:
        console.print(f"[red]Synthesis failed: {exc}[/red]")
        player.stop()
        return 1

    player.stop()

    # And the other path. The first officer and the cabin do not come out of
    # the player above: they have a second output stream of their own, so that
    # a controller never has to queue behind a safety demonstration. That
    # second stream is a separate thing for an audio stack to refuse, and
    # when it refuses, the radio is perfect and the crew are silent -- which
    # is unfalsifiable from the flight deck and is why this step exists.
    console.print("3/3  the first officer, on the cabin path...")
    if not _cabin_test(config):
        return 1

    console.print("\nIf you heard all three, audio is working.")
    console.print(f"If not, pick a different device: [bold]{command_hint('devices')}[/bold], "
                  "then set [bold]audio.output_device[/bold] in config.yaml.")
    return 0


def _cabin_test(config) -> bool:
    """Play one crew line through the crew's own output. True if it played."""
    import time

    from ..audio.io import CabinPlayer
    from ..audio.radio_fx import PROFILE_INTERCOM

    trouble: list[str] = []
    cabin = CabinPlayer(device=config.audio.output_device,
                        volume=config.immersion.volume,
                        on_trouble=trouble.append)
    try:
        synth = _configured_synth(config)
        spoken = synth.speak(
            "Positive rate, gear up. After takeoff checklist complete.",
            facility="crew", position="FO", ident="crew",
            profile=PROFILE_INTERCOM, radio=True, signal_quality=1.0,
            gender=(config.immersion.copilot_gender
                    if config.immersion.copilot_gender in ("m", "f") else ""),
            voice_key=config.immersion.copilot_voice or "",
            shaped=False,
        )
    except Exception as exc:
        console.print(f"[red]The crew could not be synthesised: {exc}[/red]")
        return False

    console.print(f"[dim]voice: {spoken.voice_key}, at "
                  f"{config.immersion.volume:g} of the radio's level[/dim]")
    cabin.play(spoken.audio, spoken.sample_rate, label="FO")
    deadline = time.monotonic() + spoken.duration_s + 15
    while cabin.busy and time.monotonic() < deadline:
        time.sleep(0.1)
    wrote = cabin._wrote
    cabin.stop()

    if trouble:
        console.print(f"[red]The cabin cannot reach the speaker: "
                      f"{trouble[0]}[/red]")
        console.print("The radio works and the crew do not, which is one "
                      "device refusing a second stream.")
        return False
    if wrote < len(spoken.audio):
        console.print(f"[yellow]Only {wrote:,} of {len(spoken.audio):,} "
                      f"samples reached the device.[/yellow]")
        return False
    return True


