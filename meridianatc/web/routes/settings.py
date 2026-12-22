"""Settings, setup installer, updates, announcements, audio tests, and controllers."""

from __future__ import annotations

from ._shared import (
    ANNOUNCEMENT_EVENTS,
    SETUP_STEPS,
    Any,
    Engine,
    FastAPI,
    InputMeter,
    Installer,
    Updater,
    __version__,
    _ConfigOnly,
    announcement_roots,
    asdict,
    asyncio,
    cfg,
    health_report,
    log,
    quit_process,
    threading,
    update_cleanup,
)

SECRETS = frozenset(path for path, setting in cfg.SETTINGS.items()
                    if setting.kind == "secret")


class SettingsRefused(Exception):
    """Some of a change could not be written; none of it was."""

    def __init__(self, errors: dict[str, dict]):
        super().__init__(", ".join(sorted(errors)))
        self.errors = errors


def _sync_plugin_ini(config) -> None:
    """Write a changed plugin port into the installed plugins' INIs.

    The INI is what the plugin actually binds; a port that only exists in
    config.yaml is a number the plugin never hears. The write is best
    effort: no plugin installed yet simply means the first install's own
    INI starts unwritten, which the resolution probing covers.
    """
    try:
        from ...xplane_plugin import sync_ini_port
        written = sync_ini_port(int(config.traffic.xplane_plugin_port))
        if written:
            log.info("plugin INI port written to %d install(s)", written)
    except Exception as exc:
        log.warning("could not write the plugin INI port: %s", exc)


def _gsx_installed() -> bool:
    try:
        from ...integrations.groundvehicles import gsx_installed
        return gsx_installed()
    except Exception:
        return False


def _settings_view(engine: Engine) -> dict[str, Any]:
    """The whole configuration, as the panel reads it, the API key left out.

    Three derived values ride along for the cards still drawn by hand: the
    test buttons, and whether GSX Pro is there to have its vehicles used.
    """
    view = asdict(engine.config)
    from ...security.secrets import resolve_secret
    for path in SECRETS:
        *sections, name = path.split(".")
        where = view
        for step in sections:
            where = where[step]
        where[name] = ""
        # The key itself is never sent, but whether one is stored is: the
        # panel draws "saved" rather than a blank box that could mean either.
        secret_path = path
        if path == "ai.api_key":
            from ...security.secrets import ai_secret_path
            secret_path = ai_secret_path(engine.config.ai.provider,
                                         engine.config.ai.host)
        where[f"{name}_set"] = bool(resolve_secret(engine.config, secret_path))
    traffic = view["traffic"]
    traffic["debug_triggers"] = bool(engine.config.traffic.debug.triggers)
    traffic["gsx_vehicles"] = bool(engine.config.traffic.handling.gsx_vehicles)
    traffic["gsx_installed"] = _gsx_installed()
    # Who flies the traffic, "auto" resolved: the choice the card lights.
    try:
        from ...integrations.fsltl import traffic_source

        sim = getattr(getattr(engine, "state", None), "source", "") or engine.config.sim.simulator
        traffic["source_resolved"] = traffic_source(engine.config.traffic, simulator=sim)
    except Exception:
        traffic["source_resolved"] = "meridianatc"
    return view


def _check_all(changes: dict) -> dict[str, Any]:
    """Each value as its setting stores it, or SettingsRefused for them all."""
    accepted: dict[str, Any] = {}
    refused: dict[str, dict] = {}
    for path, value in (changes or {}).items():
        if path in SECRETS and (value is None or not str(value).strip()):
            # Empty keeps the key that is set: the panel never had it to
            # send back.
            continue
        try:
            accepted[path] = cfg.check(path, value)
        except cfg.SettingRefused as why:
            refused[path] = {"key": why.key, "params": why.params,
                             "text": str(why)}
    if refused:
        raise SettingsRefused(refused)
    return accepted


def _switch_clone_model(engine: Engine) -> None:
    """The performance profile changed: load the other cloning model now.

    Only where the controllers are clones and that model is on disk; where it
    is not, the panel starts its download and the engine switches over when
    it arrives (the setup's own pick-up), so neither waits for a restart.
    Off the request's thread: a Chatterbox model takes seconds to load.
    """
    from ...install import _chatterbox_present

    if engine.config.voice.engine != "chatterbox":
        return
    if not _chatterbox_present(engine.config):
        return

    def switch() -> None:
        try:
            engine.use_cloned_voices()
        except Exception:                           # pragma: no cover
            log.warning("could not switch the cloning model", exc_info=True)

    threading.Thread(target=switch, name="meridianatc-clone-model",
                     daemon=True).start()


def _apply_settings(engine: Engine, payload: dict) -> set[str]:
    """Write the named settings onto the live config. Returns what changed.

    All or nothing: one value refused and nothing is written, because a
    section half saved is a screen showing something that is not so.
    """
    accepted = _check_all(payload)
    changed: set[str] = set()
    effective_ai_provider = str(accepted.get(
        "ai.provider", engine.config.ai.provider))
    effective_ai_host = str(accepted.get("ai.host", engine.config.ai.host))
    for path, value in accepted.items():
        if path in SECRETS:
            # A credential is written to the DPAPI store, never to
            # config.yaml: a settings file syncs, prints and backups well,
            # none of which a key should survive.
            from ...security.secrets import default_store
            store_path = path
            if path == "ai.api_key":
                from ...security.secrets import ai_secret_path
                store_path = ai_secret_path(effective_ai_provider,
                                            effective_ai_host)
            default_store().set(store_path, str(value))
            changed.add(path)
            continue
        if cfg.get_path(engine.config, path) == value:
            continue
        cfg.set_path(engine.config, path, value)
        # Chosen on the screen, so saved, even over a command-line option.
        release = getattr(engine.config, "release", None)
        if release is not None:
            release(path)
        changed.add(path)

    # A few take effect immediately, and it is worth the special case: nobody
    # should have to restart to turn the radio effects off or the volume down.
    if "audio.volume" in changed:
        engine.player.volume = engine.config.audio.volume
    if changed & {"traffic.radius_nm", "traffic.live.radius_nm"}:
        live = engine.config.traffic.live
        if getattr(engine, "simwatch", None) is not None:
            # Only the next read has to hear about it.
            engine.simwatch.radius_m = int(
                engine.config.traffic.radius_nm * 1852.0)
        if getattr(engine, "live_feed", None) is not None:
            # Same for the feed's next poll: its own radius where one is
            # set, else the traffic radius it follows.
            radius = (live.radius_nm or engine.config.traffic.radius_nm
                      or 5.0)
            engine.live_feed.feed.radius_nm = \
                min(max(float(radius), 5.0), 250.0)
    if "voice.hq_model" in changed:
        _switch_clone_model(engine)
    if changed & {"gsx.enabled", "gsx.control"}:
        # The link keeps its own copies, taken at startup: the loop polled
        # a link that still thought itself off, and "let the radio call
        # the tug" switched off went on calling it.
        engine.gsx.enabled = engine.config.gsx.enabled
        engine.gsx.control = engine.config.gsx.control
    if "traffic.handling.gsx_vehicles" in changed:
        engine.use_gsx_vehicles(engine.config.traffic.handling.gsx_vehicles)
    if changed & {"logging.level", "logging.console_level",
                  "logging.structured", "logging.radio"}:
        from ...logs import configure

        configure(engine.config, force=True)
    if changed & {"flight.callsign", "flight.aircraft_type",
                  "flight.departure", "flight.destination",
                  "flight.cruise_altitude_ft", "flight.ifr",
                  "flight.profile"}:
        engine.begin_session()
    elif "flight.region" in changed:
        # Only the words change: the session, its clearance and the crew
        # are left as they are.
        engine.use_region()

    # The crew are switched on and off while the flight is running, so both
    # directions have to do something now rather than at the next restart.
    if "immersion.enabled" in changed:
        if engine.config.immersion.enabled:
            engine.cabin.start()
            if engine.session is not None:
                engine.crew.begin(engine.session, engine.last_language)
        else:
            # Silence, immediately. Turning the cabin off and then listening
            # to the rest of an announcement is not turning it off.
            engine.crew.stop()
    if "immersion.volume" in changed:
        engine.cabin.volume = engine.config.immersion.volume
    # The crew's voices are read line by line, but a line in hand was
    # rendered in the old voice and the crew's language is settled when the
    # flight begins -- so without this, a new cabin voice was not heard
    # until something already queued had run out, or not at all.
    if changed & {"immersion.copilot_voice", "immersion.copilot_gender",
                  "immersion.cabin_voice", "immersion.cabin_gender",
                  "immersion.language"}:
        engine.crew.voices_changed()
    if "immersion.recordings_dir" in changed:
        engine.announcements.roots = announcement_roots(engine.config)
        engine.announcements.forget()
    # The First Officer's switch works now, not on the next launch: the
    # same paths the panel's engage/stop button takes.
    if "immersion.autonomous_flight" in changed:
        if engine.config.immersion.autonomous_flight:
            engine.engage_autonomous()
        else:
            engine.disengage_autonomous()
    if "immersion.autonomous_weather" in changed:
        flight = getattr(engine, "autonomous_flight", None)
        if flight is not None:
            enabled = bool(engine.config.immersion.autonomous_weather)
            flight._weather_reactions = enabled
            provider = getattr(flight, "enroute_weather", None)
            if provider is not None:
                provider.enabled = enabled and not engine.config.network.offline
    flight = getattr(engine, "autonomous_flight", None)
    if flight is not None:
        imm = engine.config.immersion
        if "immersion.autonomous_auto_step_climb" in changed:
            flight._auto_step_climb = bool(imm.autonomous_auto_step_climb)
        if "immersion.autonomous_chained_flights" in changed:
            flight._chained = bool(imm.autonomous_chained_flights)
        if "immersion.autonomous_ap_mode" in changed:
            flight._ap_mode = imm.autonomous_ap_mode
        if "immersion.autonomous_chain_delay_s" in changed:
            flight._chain_delay = float(imm.autonomous_chain_delay_s)
        if "immersion.autonomous_request_ifr" in changed:
            flight._request_ifr = bool(imm.autonomous_request_ifr)
        if "immersion.autonomous_use_sim_ai" in changed:
            flight._use_sim_ai = bool(imm.autonomous_use_sim_ai)
        if "immersion.autonomous_manage_comms" in changed:
            flight._manage_radio = bool(imm.autonomous_manage_comms)
        if "immersion.autonomous_service_turnaround" in changed:
            flight._turnaround_service = bool(imm.autonomous_service_turnaround)
        if "immersion.autonomous_divert_reserve_min" in changed:
            flight._reserve_min = float(imm.autonomous_divert_reserve_min or 45.0)

    # Asking for the simulator is asking for it now, not on the next launch.
    if "sim.enabled" in changed:
        engine.want_simulator(engine.config.sim.enabled)

    # The delivery layers are read once, at construction, and every rendering
    # is cached -- so without both halves of this a pilot turns the wind off,
    # hears it on the next four transmissions, and reasonably concludes the
    # switch does nothing. The cache is the expensive half and is thrown away
    # rather than filtered: the settings changed for every voice at once.
    if any(path.startswith("delivery.") for path in changed):
        from ...audio.imperfections import from_config as imperfections_for
        from ...audio.prosody import from_config as prosody_for
        engine.synth.imperfections = imperfections_for(
            engine.config.delivery.imperfections)
        engine.synth.prosody = prosody_for(engine.config.delivery.prosody)
        # The receiver's balance is the third layer read at construction:
        # left out, its sliders saved and the cache emptied to render the
        # same sound again.
        from ...audio.tone import from_config as tone_for
        engine.synth.tone = tone_for(engine.config.delivery.tone)
        engine.synth.forget()
    return changed


def _announcements(engine: Engine) -> dict[str, Any]:
    """What recorded announcements are installed, and where they are.

    The folder is the whole of the setup, so the settings screen has to be
    able to say whether anything was found in it. "I put the files there and
    nothing happened" is otherwise unanswerable.
    """
    library = engine.announcements
    try:
        found = library.count
        packs = library.airlines()
    except Exception as exc:
        log.debug("could not read the announcements folder: %s", exc)
        found, packs = 0, []
    return {
        "folders": [str(root) for root in library.roots],
        "count": found,
        "airlines": packs,
        "events": list(ANNOUNCEMENT_EVENTS),
    }


def _controllers(rescan: bool | str = "auto") -> dict[str, Any]:
    """The game controllers for the push-to-talk list.

    Asked every two seconds while Settings is open, so a yoke plugged in
    then appears without the page being reloaded; a rescan restarts SDL's
    joystick subsystem on its own thread, which no longer disturbs a
    button push-to-talk is reading (audio/controllers.py).
    """
    from ...audio.io import JoystickPushToTalk

    found, reason = JoystickPushToTalk.scan(rescan=rescan)
    here = {c.name for c in found}
    return {
        "joysticks": [{"id": c.id, "index": c.index, "name": c.name,
                       "buttons": c.buttons} for c in found],
        "reason": reason,
        "known": [n for n in JoystickPushToTalk.remembered() if n not in here],
    }


def _controller_routes(app: FastAPI) -> None:
    """The two controller routes both apps have: the list, refreshed while
    Settings is open, and the report a user attaches to an issue."""

    @app.get("/api/controllers")
    async def controllers() -> dict:
        # Asked every two seconds: a full restart only when one is due.
        return await asyncio.to_thread(_controllers, "auto")

    @app.post("/api/controllers/report")
    async def controller_report() -> dict:
        from ...audio.controllers import write_report

        try:
            path = await asyncio.to_thread(write_report, 10.0)
        except Exception as exc:
            log.warning("controller report failed: %s", exc)
            return {"ok": False, "reason": str(exc)}
        return {"ok": True, "path": str(path)}


#: What a first officer says when the pilot asks to hear them: their name,
#: then a line they would really say. In the voice's own language, because
#: that is the language a pinned voice speaks in -- a Supertonic speaker
#: follows the crew into any of theirs, anything else stays in its own.
PREVIEW_LINES: dict[str, str] = {
    "en": "Hello captain, {name} here, in the right seat today. Before start checklist complete, ready when you are.",
    "de": "Hallo Kapitän, hier ist {name}, heute auf dem rechten Sitz. Checkliste vor dem Anlassen erledigt, bereit, wenn Sie es sind.",
    "fr": "Bonjour commandant, ici {name}, en place droite aujourd'hui. Check-list avant mise en route terminée, quand vous voulez.",
    "es": "Hola comandante, soy {name}, hoy en el asiento derecho. Lista de antes de arrancar completada, cuando quiera.",
    "it": "Buongiorno comandante, sono {name}, oggi al posto di destra. Checklist prima dell'avviamento completata, quando vuole.",
    "nl": "Hallo gezagvoerder, met {name}, vandaag op de rechterstoel. Checklist voor het starten compleet, wanneer u wilt.",
    "pt": "Olá comandante, aqui é {name}, hoje no assento da direita. Checklist antes da partida completo, quando quiser.",
    "pl": "Dzień dobry, kapitanie, tu {name} na prawym fotelu. Lista kontrolna przed uruchomieniem zakończona, kiedy pan zechce.",
    "cs": "Dobrý den, kapitáne, tady {name} na pravém sedadle. Kontrolní seznam před spouštěním dokončen, až budete chtít.",
    "ru": "Здравствуйте, командир, это {name}, сегодня в правом кресле. Карта перед запуском выполнена, по готовности.",
    "bg": "Здравейте, капитане, тук е {name} на дясната седалка. Проверката преди стартиране е завършена, когато сте готов.",
    "ro": "Bună ziua, comandante, sunt {name}, azi pe scaunul din dreapta. Lista de verificare înainte de pornire completă, când doriți.",
    "lv": "Labdien, kapteini, šeit {name} labajā sēdeklī. Kontrolsaraksts pirms palaišanas pabeigts, kad esat gatavs.",
    "is": "Góðan daginn, flugstjóri, þetta er {name} í hægra sætinu. Gátlisti fyrir gangsetningu búinn, þegar þú ert tilbúinn.",
    "id": "Halo kapten, saya {name}, hari ini di kursi kanan. Daftar periksa sebelum menyalakan mesin selesai, silakan kapan saja.",
    "hi": "नमस्ते कैप्टन, मैं {name}, आज दाईं सीट पर। स्टार्ट से पहले की चेकलिस्ट पूरी, जब आप तैयार हों।",
    "ur": "السلام علیکم کیپٹن، میں {name} ہوں، آج دائیں نشست پر۔ اسٹارٹ سے پہلے کی چیک لسٹ مکمل، جب آپ تیار ہوں۔",
}


def _first_officer_preview(synth, config, voice: str):
    """Render the first officer saying hello, in one voice or one cast.

    ``voice`` is what the picker holds: a voice key, or "auto", "m" or "f",
    which are cast the way the crew cast them, from the aeroplane's callsign,
    so what is heard is who would be in the seat. Returns the transmission,
    the name it gave and the words.
    """
    from ...atc.crew_lines import FIRST_OFFICER
    from ...audio import aboard
    from ...audio.radio_fx import PROFILE_INTERCOM
    from ...audio.voices import language_of, person_name

    voice = (voice or "").strip()
    if voice in ("", "auto", "m", "f"):
        callsign = (config.flight.callsign or "").strip() or "crew"
        key = synth.cast(callsign, FIRST_OFFICER, callsign, language="en",
                         gender=voice if voice in ("m", "f") else "")
    else:
        key = voice
    # A cast comes back as an identity, "key#speaker" for a multi-speaker
    # model; the key is what renders.
    bare = key.split("#", 1)[0]
    language = language_of(bare) or "en"
    name = person_name(key) or person_name(bare) or "Alex"
    text = PREVIEW_LINES.get(language, PREVIEW_LINES["en"]).format(name=name)
    profile = (aboard.CREW_INTERCOM if config.immersion.realism
               else PROFILE_INTERCOM)
    transmission = synth.speak(
        text, facility="preview", position=FIRST_OFFICER, ident="preview",
        language=language, profile=profile, radio=True, signal_quality=1.0,
        voice_key=bare, shaped=False)
    return transmission, name, text


def _devices(engine_name: str = "auto") -> dict[str, Any]:
    """What the machine can record from and play to, for the settings screen."""
    inputs: list[dict] = []
    outputs: list[dict] = []
    try:
        from ...audio.io import list_audio_devices

        found_in, found_out = list_audio_devices()
        inputs = [{"index": i, "name": n} for i, n in found_in]
        outputs = [{"index": i, "name": n} for i, n in found_out]
    except Exception as exc:
        log.debug("audio devices unavailable: %s", exc)

    joysticks: list[dict] = []
    # Why there are none, when there are none. Telling somebody who has just
    # installed pygame-ce to install pygame-ce is worse than saying nothing.
    reason = ""
    # Controllers this computer has met before but cannot see now. Naming the
    # missing yoke is the difference between "nothing found" and "your yoke is
    # not switched on", which is the thing the pilot actually needs told.
    known: list[str] = []
    try:
        listed = _controllers()
        joysticks, reason, known = (listed["joysticks"], listed["reason"],
                                    listed["known"])
    except Exception as exc:
        reason = str(exc)
        log.debug("controllers unavailable: %s", exc)

    # The voices actually installed, so the crew pickers offer people who
    # exist. A catalogue entry that has not been downloaded is not a choice,
    # it is a silence waiting to happen.
    voices: list[dict] = []
    try:
        from ...audio.voices import VoiceRegistry, person_name

        seen: set[str] = set()
        for spec in VoiceRegistry(engine=engine_name).available():
            # A pin is a key, and a multi-speaker model is one key for
            # several people: listing each of them offered choices that all
            # saved as the same thing, and rendered as its first speaker.
            if spec.key in seen:
                continue
            seen.add(spec.key)
            voices.append({
                "key": spec.key,
                "name": spec.speaker_name or spec.name.replace("_", " ").title(),


                "person": person_name(spec),
                "gender": spec.gender,
                "accent": spec.accent,
                "language": spec.language,
            })
        voices.sort(key=lambda v: (v["language"], v["accent"], v["gender"],
                                   v["person"] or v["name"]))
    except Exception as exc:
        log.debug("voices unavailable: %s", exc)

    return {"inputs": inputs, "outputs": outputs, "joysticks": joysticks,
            "joystick_reason": reason, "joystick_known": known,
            "voices": voices}


# --------------------------------------------------------------------------




def _device_value(device: str) -> int | str | None:
    """A device as the screen names it: blank is the system default."""
    return cfg.check("audio.input_device", device)


def _plan_view(plan) -> dict[str, Any]:
    """The four things the setup screen shows from a loaded plan."""
    if plan is None:
        return {}
    return {"callsign": plan.callsign, "aircraft_type": plan.aircraft_type,
            "departure": plan.origin, "destination": plan.destination,
            "cruise_altitude_ft": plan.cruise_altitude_ft}




def register(app: FastAPI, engine: Engine, broadcaster) -> None:
    """Register main-app settings, installer, updater, and audio-test routes."""
    # The installer is per-app rather than per-request: it owns a worker
    # thread and a 1.5 GB download, and two of those must never exist at once.
    # Every change it reports goes out on the same socket the panel is already
    # listening to, so the bar moves without the page asking.
    def _setup_changed(state: dict) -> None:
        """Tell the panel, and tell the engine when the voices have landed.

        The engine reads the voice folder at startup and keeps the answer, so
        a download that finishes while it is running counted for nothing until
        the program was restarted -- which is exactly what the panel used to
        have to say. Running the step again over a finished install is
        harmless: the refresh is a directory listing.
        """
        broadcaster.publish({"kind": "setup", "setup": state})
        voices = next((step for step in state.get("steps", [])
                       if step.get("key") == "voices"), None)
        if not voices or state.get("running"):
            return
        if voices.get("state") not in ("done", "skipped"):
            return

        def pick_up() -> None:
            # Off the installer's thread: loading Kokoro is 300 MB and a
            # couple of seconds, and the panel should not be waiting on it to
            # be told the download finished.
            # The cloned voices were asked for by name, so asking is also the
            # pilot choosing them: the controllers switch over as well.
            try:
                if state.get("hq") and state.get("hq_available"):
                    engine.use_cloned_voices()
                else:
                    engine.voices_installed()
            except Exception:                        # pragma: no cover
                log.debug("could not pick up the new voices", exc_info=True)

        threading.Thread(target=pick_up, name="meridianatc-voices",
                         daemon=True).start()

    installer = Installer(engine.config, on_change=_setup_changed)

    @app.get("/api/setup")
    async def setup_state() -> dict:
        """What is installed, and what the installer is doing about it."""
        return installer.state()

    @app.post("/api/setup")
    async def setup_start(body: dict | None = None) -> dict:
        """Fetch the missing pieces, or the named ones.

        Returns immediately: the work is minutes long and the answer the page
        wants is "yes, it has begun", after which it watches the socket.
        """
        body = body or {}
        if engine.config.network.offline:
            # Downloads are network use: the offline switch has to mean it.
            return {"started": False,
                    "error": "offline mode is on -- turn it off to download",
                    "setup": installer.state()}
        raw_steps = body.get("steps")
        if raw_steps is None:
            steps = installer.missing() or list(SETUP_STEPS)
        elif isinstance(raw_steps, (list, tuple)):
            steps = list(raw_steps) or installer.missing() or list(SETUP_STEPS)
        else:
            return {"started": False,
                    "error": "steps must be a list",
                    "setup": installer.state()}
        started = installer.start(
            [str(key) for key in steps],
            force=bool(body.get("force")),
            all_voices=bool(body.get("all_voices")),
            hq=bool(body.get("hq")),
            vatglasses=bool(body.get("vatglasses")),
        )
        return {"started": started, "setup": installer.state()}

    @app.post("/api/setup/cancel")
    async def setup_cancel() -> dict:
        installer.cancel()
        return {"setup": installer.state()}


    @app.post("/api/ptt/learn")
    async def learn_ptt_button() -> dict:
        """Wait for a controller button, and say which one was pressed.

        The joystick is read here rather than in the browser: the button that
        matters is on a yoke the panel may be running on a different machine
        from, and the pilot should not have to have the window in focus to
        press it.

        Only reports it. Saving goes through the ordinary settings path, so
        the same rules about what needs a restart apply.
        """
        from ...audio.io import JoystickPushToTalk

        found = await asyncio.to_thread(JoystickPushToTalk.learn, 8.0)
        if found is None:
            devices, reason = await asyncio.to_thread(JoystickPushToTalk.scan)
            return {"ok": False, "reason": reason or "nothing pressed",
                    "devices": len(devices)}
        controller, button = found
        return {"ok": True, "id": controller.id, "index": controller.index,
                "button": button, "name": controller.name}

    _controller_routes(app)

    meter = InputMeter()

    @app.get("/api/mic/level")
    async def mic_level(device: str = "") -> dict:
        """How loud the microphone is, for the setup screen's bar."""
        try:
            selected = _device_value(device)
        except cfg.SettingRefused as exc:
            return {"ok": False, "error": str(exc), "level": 0.0}
        return await asyncio.to_thread(meter.read, selected)

    @app.get("/api/settings")
    async def settings() -> dict:
        """The configuration, and the choices only the machine knows
        (devices, voices)."""
        devices = await asyncio.to_thread(_devices, engine.config.voice.engine)
        return {"config": _settings_view(engine),
                "version": __version__,
                "devices": devices,
                "announcements": _announcements(engine)}

    # ------------------------------------------------------------------
    # a newer version (meridianatc/update.py)
    # ------------------------------------------------------------------

    updater = Updater(
        on_change=lambda state: broadcaster.publish(
            {"kind": "update", "update": state}),
        skipped_version=engine.config.ui.skipped_version)
    update_cleanup()
    if engine.config.ui.check_updates and not engine.config.network.offline:
        updater.check_in_background()

    @app.get("/api/update")
    async def update_state() -> dict:
        return updater.snapshot()

    @app.post("/api/update/check")
    async def update_check() -> dict:
        """Asked for from Settings, so asked whatever ``check_updates`` says --
        but never when offline mode has all network use switched off."""
        if engine.config.network.offline:
            return {**updater.snapshot(), "checked": True,
                    "error": "offline mode is on"}
        return await asyncio.to_thread(updater.check)

    @app.post("/api/update/download")
    async def update_download() -> dict:
        if engine.config.network.offline:
            return {"started": False,
                    "update": {**updater.snapshot(),
                               "error": "offline mode is on"}}
        return {"started": updater.download(), "update": updater.snapshot()}

    @app.post("/api/update/cancel")
    async def update_cancel() -> dict:
        updater.cancel()
        return updater.snapshot()

    @app.post("/api/update/skip")
    async def update_skip(body: dict | None = None) -> dict:
        """This version is not wanted: never offered again, a later one is."""
        version = str((body or {}).get("version") or "")
        updater.skip(version)
        await commit({"ui.skipped_version": version})
        return updater.snapshot()

    @app.post("/api/update/apply")
    async def update_apply() -> dict:
        """Hand over to the batch file and close; it starts the new one."""
        ok = await asyncio.to_thread(updater.apply, quit_process)
        return {"ok": ok, "update": updater.snapshot()}

    @app.post("/api/announcements/rescan")
    async def rescan_announcements() -> dict:
        """Look at the folder again, now.

        The library re-reads itself every half minute anyway, which is right
        while flying. Somebody who has just dropped a pack in and is standing
        at the settings screen should not have to wait for it.
        """
        engine.announcements.roots = announcement_roots(engine.config)
        engine.announcements.forget()
        return {"ok": True, "announcements": _announcements(engine)}

    async def commit(changes: dict) -> dict:
        """Check, apply and write a change: the one path every write takes.

        Some settings take effect on the next transmission and some need the
        program restarted; ``restart_required`` says which of these did,
        rather than letting the pilot wonder why the recogniser is still in
        the old language.
        """
        try:
            changed = _apply_settings(engine, changes)
        except SettingsRefused as refused:
            first = next(iter(refused.errors.values()))
            return {"ok": False, "errors": refused.errors,
                    "error": first["text"],
                    "config": _settings_view(engine)}
        if any(name.startswith("ptt.") for name in changed):
            # The listener is built from these, so it has to be built again.
            # Off the event loop: stopping one joins its polling thread.
            await asyncio.to_thread(engine.rebind_ptt)
        if changed:
            try:
                engine.config.save()
            except Exception as exc:
                log.warning("could not write config.yaml: %s", exc)
                return {"ok": False, "error": f"could not save: {exc}",
                        "config": _settings_view(engine)}
        if "traffic.xplane_plugin_port" in changed:
            _sync_plugin_ini(engine.config)
        return {
            "ok": True,
            "changed": sorted(changed),
            "restart_required": sorted(
                path for path in changed if cfg.SETTINGS[path].restart),
            "config": _settings_view(engine),
        }

    @app.post("/api/settings")
    async def update_settings(payload: dict) -> dict:
        """Settings by their full paths: ``{"traffic.density": 0.5}``."""
        return await commit(payload or {})

    @app.post("/api/sound-test")
    async def sound_test() -> dict:
        """Prove the audio path, in the voice of whoever is on frequency."""
        station = engine.station
        if station is None:
            return {"ok": False, "error": "tune a frequency first"}
        language = engine._language_for(station.ident, engine.last_language)
        p = engine.brain.for_station(station, language)
        session = engine.session
        if session is None:
            return {"ok": False, "error": "no flight yet"}
        # A preview is not a language change: the phraseology wants the
        # voice's language on the aircraft, but the flight keeps its own.
        lock = getattr(engine, "_text_lock", None)
        if lock is not None:
            with lock:
                had_language = session.aircraft.language
                session.aircraft.language = \
                    "fr" if getattr(p, "dialect", "") == "fr" else "en"
                try:
                    text = p.radio_check(session.aircraft)
                finally:
                    session.aircraft.language = had_language
        else:
            had_language = session.aircraft.language
            session.aircraft.language = \
                "fr" if getattr(p, "dialect", "") == "fr" else "en"
            try:
                text = p.radio_check(session.aircraft)
            finally:
                session.aircraft.language = had_language
        engine.emit("atc", text, station.callsign)
        await asyncio.to_thread(engine.speak, text, station, False, language)
        return {"ok": True, "text": text}

    @app.post("/api/crew-test")
    async def crew_test() -> dict:
        """Hear the crew, without waiting for a flight to reach a cue.

        Picking a voice you cannot hear is picking blind, and the alternative
        to this button is taxiing out to find out whether the first officer
        sounds right.
        """
        from ...atc.crew_lines import CABIN_PA, FIRST_OFFICER, INTERCOM, PURSER, Line

        if not engine.config.immersion.enabled:
            return {"ok": False, "error": "the crew are switched off"}
        engine.cabin.start()
        session = engine.session
        if session is not None:
            engine.crew.begin(session, engine.last_language)

        lines = []
        if engine.config.immersion.copilot:
            lines.append(Line(FIRST_OFFICER,
                              "Flight deck check complete, ready when you are.",
                              INTERCOM))
        if engine.config.immersion.cabin:
            lines.append(Line(PURSER,
                              "Ladies and gentlemen, welcome aboard. The cabin "
                              "crew are completing their checks.",
                              CABIN_PA, chime="up"))
        if not lines:
            return {"ok": False, "error": "nobody is switched on"}
        for line in lines:
            await asyncio.to_thread(engine.crew.say, line)
        return {"ok": True, "text": lines[0].text}

    @app.post("/api/voice-preview")
    async def voice_preview(body: dict | None = None) -> dict:
        """Hear one first officer before choosing them.

        Not the crew test: this must work with the crew switched off -- the
        first-run setup offers the voice before anybody has turned immersion
        on -- and must play the voice in the picker, not the one saved.
        """
        voice = str((body or {}).get("voice") or "auto")
        try:
            transmission, name, text = await asyncio.to_thread(
                _first_officer_preview, engine.synth, engine.config, voice)
        except Exception as exc:
            log.warning("voice preview failed: %s", exc)
            return {"ok": False, "error": str(exc)}
        engine.cabin.play(transmission.audio, transmission.sample_rate,
                          label="preview")
        return {"ok": True, "name": name, "text": text}




def register_setup(app: FastAPI, config, broadcaster, installer) -> None:
    """Register setup-mode endpoints (before navigation database exists)."""
    @app.get("/api/setup")
    async def setup_state() -> dict:
        return installer.state()

    @app.post("/api/setup")
    async def setup_start(body: dict | None = None) -> dict:
        body = body or {}
        if config.network.offline:
            # Downloads are network use: the offline switch has to mean it.
            return {"started": False,
                    "error": "offline mode is on -- turn it off to download",
                    "setup": installer.state()}
        raw_steps = body.get("steps")
        if raw_steps is None:
            steps = installer.missing() or list(SETUP_STEPS)
        elif isinstance(raw_steps, (list, tuple)):
            steps = list(raw_steps) or installer.missing() or list(SETUP_STEPS)
        else:
            return {"started": False,
                    "error": "steps must be a list",
                    "setup": installer.state()}
        started = installer.start([str(key) for key in steps],
                                  force=bool(body.get("force")),
                                  all_voices=bool(body.get("all_voices")),
                                  hq=bool(body.get("hq")),
                                  vatglasses=bool(body.get("vatglasses")))
        return {"started": started, "setup": installer.state()}

    @app.post("/api/setup/cancel")
    async def setup_cancel() -> dict:
        installer.cancel()
        return {"setup": installer.state()}

    @app.get("/api/doctor")
    async def doctor_view() -> dict:
        return await asyncio.to_thread(health_report, config)

    # Built on the first preview, not at start: on a first run the voices
    # arrive while the setup is open, and a synthesiser made before them
    # would know of none.
    preview: dict[str, Any] = {}
    preview_lock = threading.Lock()

    def _preview(voice: str) -> dict:
        from ...audio.io import RadioPlayer
        from ...cli import _configured_synth

        with preview_lock:
            if "synth" not in preview:
                preview["synth"] = _configured_synth(config)
            else:
                preview["synth"].refresh()
            device = config.audio.output_device
            if device == "":
                device = None
            if "player" not in preview or preview.get("device") != device:
                if "player" in preview:
                    preview["player"].stop()
                preview["player"] = RadioPlayer(device=device)
                preview["device"] = device
            transmission, name, text = _first_officer_preview(
                preview["synth"], config, voice)
            preview["player"].play(transmission.audio, transmission.sample_rate)
            return {"ok": True, "name": name, "text": text}

    @app.post("/api/voice-preview")
    async def voice_preview(body: dict | None = None) -> dict:
        try:
            return await asyncio.to_thread(
                _preview, str((body or {}).get("voice") or "auto"))
        except Exception as exc:
            log.warning("voice preview failed: %s", exc)
            return {"ok": False, "error": str(exc)}

    @app.get("/api/settings")
    async def settings() -> dict:
        """The configuration and the machine's devices, for the first run.

        There is no engine to apply a change to, so a change is only
        written to the file, and the engine reads it when it first starts.
        That is all the first run needs: the onboarding chooses the
        microphone, the key and the SimBrief account while the downloads
        run, and none of those can wait for the program to be restarted.
        """
        # The voices are likely what is still downloading: the list is what
        # is on disk now, and the setup asks again when it reaches them.
        devices = await asyncio.to_thread(_devices, config.voice.engine)
        return {"config": _settings_view(_ConfigOnly(config)),
                "version": __version__,
                "setup_only": True,
                "devices": devices,
                "announcements": {"folders": [], "count": 0,
                                  "airlines": [],
                                  "events": list(ANNOUNCEMENT_EVENTS)}}

    def write(changes: dict) -> dict:
        try:
            accepted = _check_all(changes)
        except SettingsRefused as refused:
            first = next(iter(refused.errors.values()))
            return {"ok": False, "errors": refused.errors,
                    "error": first["text"],
                    "config": _settings_view(_ConfigOnly(config))}
        changed = set()
        effective_ai_provider = str(accepted.get("ai.provider", config.ai.provider))
        effective_ai_host = str(accepted.get("ai.host", config.ai.host))
        for path, value in accepted.items():
            if path in SECRETS:
                # As in the running panel: a credential goes to the DPAPI
                # store, never into config.yaml.
                from ...security.secrets import default_store
                store_path = path
                if path == "ai.api_key":
                    from ...security.secrets import ai_secret_path
                    store_path = ai_secret_path(effective_ai_provider,
                                                effective_ai_host)
                default_store().set(store_path, str(value))
                changed.add(path)
                continue
            if cfg.get_path(config, path) != value:
                cfg.set_path(config, path, value)
                release = getattr(config, "release", None)
                if release is not None:
                    release(path)
                changed.add(path)
        if changed:
            try:
                config.save()
            except Exception as exc:
                log.warning("could not write config.yaml: %s", exc)
                return {"ok": False, "error": f"could not save: {exc}",
                        "config": _settings_view(_ConfigOnly(config))}
        if "traffic.xplane_plugin_port" in changed:
            _sync_plugin_ini(config)
        # Nothing is running yet, so nothing has to be restarted for it.
        return {"ok": True, "changed": sorted(changed),
                "restart_required": [],
                "config": _settings_view(_ConfigOnly(config))}

    @app.post("/api/settings")
    async def update_settings(payload: dict) -> dict:
        return await asyncio.to_thread(write, payload or {})

    meter = InputMeter()

    @app.get("/api/mic/level")
    async def mic_level(device: str = "") -> dict:
        try:
            selected = _device_value(device)
        except cfg.SettingRefused as exc:
            return {"ok": False, "error": str(exc), "level": 0.0}
        return await asyncio.to_thread(meter.read, selected)

    @app.post("/api/ptt/learn")
    async def learn_ptt_button() -> dict:
        from ...audio.io import JoystickPushToTalk

        found = await asyncio.to_thread(JoystickPushToTalk.learn, 8.0)
        if found is None:
            devices, reason = await asyncio.to_thread(JoystickPushToTalk.scan)
            return {"ok": False, "reason": reason or "nothing pressed",
                    "devices": len(devices)}
        controller, button = found
        return {"ok": True, "id": controller.id, "index": controller.index,
                "button": button, "name": controller.name}

    _controller_routes(app)

    @app.post("/api/simbrief")
    async def simbrief(payload: dict) -> dict:
        """Fetch the plan and keep it in the file, for the engine to start on.

        The same fields :meth:`Engine.apply_flight_plan` fills, written to
        ``flight`` so the first session begins with them.
        """
        from ...integrations.simbrief import SimBriefError, fetch

        user = (payload.get("username") or "").strip()
        try:
            plan = await asyncio.to_thread(fetch, user
                                           or config.simbrief.username)
        except SimBriefError as why:
            return {"ok": False, "error": str(why)}
        except Exception as exc:                    # pragma: no cover
            return {"ok": False, "error": str(exc)}
        changes = {"flight.departure": plan.origin,
                   "flight.destination": plan.destination}
        if user:
            changes["simbrief.username"] = user
        if plan.callsign:
            changes["flight.callsign"] = plan.callsign
        if plan.aircraft_type:
            changes["flight.aircraft_type"] = plan.aircraft_type
        if plan.cruise_altitude_ft:
            changes["flight.cruise_altitude_ft"] = plan.cruise_altitude_ft
        saved = await asyncio.to_thread(write, changes)
        if not saved.get("ok"):
            return saved
        return {"ok": True, "plan": plan.described, "flight": _plan_view(plan),
                "settings": saved["config"]}

