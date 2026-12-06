"""Modular CLI command handlers."""

from .common import *  # noqa: F403
from .common import (
    _apply_overrides,
    _coerce,
    _port,
    _print_event,
    _set_fields,
    _set_flight,
)
from .run_cmds import (
    HELP,
    _console_loop,
    _show_frequencies,
    _show_position,
    _who_is_on,
    cmd_app,
    cmd_gui,
    cmd_run,
)
from .setup_cmds import (
    _cabin_test,
    _configured_synth,
    _speak_once,
    cmd_atis,
    cmd_devices,
    cmd_doctor,
    cmd_say,
    cmd_setup,
    cmd_sound_test,
    cmd_xplane_plugin,
)
from .sim_cmds import (
    _add_frequency,
    _audit_frequencies,
    _checklist_row,
    _controllers_why,
    _enroute_reason,
    _fir_frequencies,
    _frequencies_from_sim,
    _report_tug,
    _route_reason,
    _tail_json,
    _tail_lines,
    _traffic_against_the_simulator,
    cmd_controllers,
    cmd_freq,
    cmd_gsx,
    cmd_logs,
    cmd_online,
    cmd_simbrief,
    cmd_traffic,
)
