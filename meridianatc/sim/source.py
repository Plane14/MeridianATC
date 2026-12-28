"""Where aircraft state comes from.

Three sources implement the same interface:

* :class:`SimConnectSource` talks to Microsoft Flight Simulator. It is the real
  one, and it is deliberately forgiving: MSFS variables change names between
  versions, wrappers disagree about units, and a variable that is missing must
  degrade to a sensible default rather than crash a flight in progress.

* :class:`ManualSource` is driven by the operator, for testing the whole ATC
  stack -- voices, frequencies, phraseology -- with no simulator installed.

* :class:`ReplaySource` plays back a recorded flight, which is what makes the
  test suite able to check a whole departure without a human at the controls.
"""

from __future__ import annotations

import contextlib
import ctypes
import functools
import logging
import math
import re
import threading
import time
from collections.abc import Iterable
from dataclasses import dataclass, fields, replace
from typing import Protocol

from .capabilities import capabilities as sim_capabilities
from .models import MSFS_ALIASES, msfs_model_key
from .msfs_pushback import MsfsPushback
from .serial import serialize
from .state import AircraftState, floats_said, normalize_angle

log = logging.getLogger(__name__)


def serialized_methods(*names: str):
    """Serialize a simulator source's public I/O on one re-entrant lock.

    The runtime reads telemetry on its own thread while control, radio and
    test callers write from others. SimConnect's wrapper is not thread-safe,
    and even X-Plane's UDP socket must not interleave multi-step operations.
    The lock is re-entrant because public connect/read helpers deliberately
    call one another.
    """

    def decorate(cls):
        for name in names:
            original = cls.__dict__.get(name)
            if original is None or isinstance(original, property):
                continue

            @functools.wraps(original)
            def locked(self, *args, _original=original, **kwargs):
                lock = getattr(self, "_io_lock", None)
                if lock is None:
                    # Tests occasionally instantiate with __new__; production
                    # constructors assign the shared lock before exposure.
                    lock = self._io_lock = threading.RLock()
                with lock:
                    return _original(self, *args, **kwargs)

            setattr(cls, name, locked)
        return cls

    return decorate


class StateSource(Protocol):
    """Anything that can report the current aircraft state."""

    def connect(self) -> bool: ...
    def read(self) -> AircraftState: ...
    def close(self) -> None: ...
    @property
    def connected(self) -> bool: ...


class RadioWriter(Protocol):
    """A source the radios can also be set *through*.

    Reading the aeroplane is not enough once the panel is the thing you tune
    from. A frequency picked on the Frequencies screen has to end up in the
    aircraft's radio, or the pilot is talking to a controller their own COM1
    has never heard of -- and the moment they touch the radio stack in the
    cockpit, whatever they had picked here is gone.
    """

    def set_com(self, mhz: float, radio: int = 1,
                standby: bool = False) -> bool: ...
    def swap_com(self, radio: int = 1) -> bool: ...
    def set_nav(self, mhz: float, radio: int = 1) -> bool: ...
    def set_adf(self, khz: float, radio: int = 1) -> bool: ...
    def pushback(self) -> bool: ...
    def set_squawk(self, code: str) -> bool: ...


# --------------------------------------------------------------------------
# the batched read
# --------------------------------------------------------------------------


class _BatchHeader(ctypes.Structure):
    """A ``SIMCONNECT_RECV_SIMOBJECT_DATA_BYTYPE`` up to ``dwData``.

    The data follows the header immediately: the datums of the definition,
    packed in the order they were added. Everything in the batch is asked
    for as FLOAT64, so what follows is that many contiguous doubles.
    """

    _pack_ = 1
    _fields_ = [
        ("dwSize", ctypes.c_uint32),
        ("dwVersion", ctypes.c_uint32),
        ("dwID", ctypes.c_uint32),
        ("dwRequestID", ctypes.c_uint32),
        ("dwObjectID", ctypes.c_uint32),
        ("dwDefineID", ctypes.c_uint32),
        ("dwFlags", ctypes.c_uint32),
        ("dwentrynumber", ctypes.c_uint32),
        ("dwoutof", ctypes.c_uint32),
        ("dwDefineCount", ctypes.c_uint32),
    ]


class _ExcHeader(ctypes.Structure):
    """The 24-byte header of ``SIMCONNECT_RECV_EXCEPTION``."""

    _pack_ = 1
    _fields_ = [
        ("dwSize", ctypes.c_uint32),
        ("dwVersion", ctypes.c_uint32),
        ("dwID", ctypes.c_uint32),
        ("dwException", ctypes.c_uint32),
        ("UNKNOWN_SENDID", ctypes.c_uint32),
        ("UNKNOWN_INDEX", ctypes.c_uint32),
    ]


def _exception_id() -> int:
    """The message id carrying a simulator refusal, from the wrapper."""
    try:
        from SimConnect.Enum import SIMCONNECT_RECV_ID

        return int(SIMCONNECT_RECV_ID.SIMCONNECT_RECV_ID_EXCEPTION)
    except Exception:
        return 1


def _bytype_id() -> int:
    """The message id carrying a by-type data reply, from the wrapper."""
    try:
        from SimConnect.Enum import SIMCONNECT_RECV_ID

        return int(SIMCONNECT_RECV_ID.SIMCONNECT_RECV_ID_SIMOBJECT_DATA_BYTYPE)
    except Exception:
        return 9


def _objectdata_ids() -> frozenset:
    """The ids a one-object reply can arrive under.

    A by-type ask against everything in a radius answers as
    ``SIMOBJECT_DATA_BYTYPE``; the same ask for the USER object answers
    as ``SIMOBJECT_DATA`` -- the layouts are the same to ``dwData``,
    the id is not, and a check for only the by-type id reads its own
    replies as somebody else's traffic for ever.
    """
    ids = {_bytype_id()}
    try:
        from SimConnect.Enum import SIMCONNECT_RECV_ID

        ids.add(int(SIMCONNECT_RECV_ID.SIMCONNECT_RECV_ID_SIMOBJECT_DATA))
    except Exception:
        ids.add(8)
    return frozenset(ids)


def _datatype_id(name: str, fallback: int) -> int:
    try:
        from SimConnect.Enum import SIMCONNECT_DATATYPE

        return int(getattr(SIMCONNECT_DATATYPE, f"SIMCONNECT_DATATYPE_{name}"))
    except Exception:
        return fallback


def _user_type() -> int:
    try:
        from SimConnect.Enum import SIMCONNECT_SIMOBJECT_TYPE

        return int(SIMCONNECT_SIMOBJECT_TYPE.SIMCONNECT_SIMOBJECT_TYPE_USER)
    except Exception:
        return 0


def _unused() -> int:
    try:
        from SimConnect.Constants import SIMCONNECT_UNUSED

        return int(SIMCONNECT_UNUSED)
    except Exception:
        return -1


# --------------------------------------------------------------------------
# frequency decoding
# --------------------------------------------------------------------------


def decode_frequency(raw) -> float:
    """Turn whatever SimConnect returned into MHz.

    The same variable comes back as MHz, kHz, Hz or packed BCD depending on the
    unit the wrapper asked for and the simulator version, and all four are
    plausible-looking numbers. Each is recognised by its magnitude, and BCD by
    the fact that its nibbles decode to a valid airband channel.
    """
    if raw is None:
        return 0.0
    try:
        value = float(raw)
    except (TypeError, ValueError, OverflowError):
        return 0.0
    if not math.isfinite(value) or value <= 0:
        return 0.0

    # Already MHz.
    if 118.0 <= value <= 136.999:
        return round(value, 3)
    # kHz, e.g. 121900.
    if 118000.0 <= value <= 136999.0:
        return round(value / 1000.0, 3)
    # Hz.
    if 118_000_000.0 <= value <= 136_999_999.0:
        return round(value / 1_000_000.0, 3)

    # BCD16: 0x2190 means 121.90, with the leading "1" implied.
    packed = int(value)
    if 0 < packed <= 0xFFFF:
        digits = []
        for shift in (12, 8, 4, 0):
            nibble = (packed >> shift) & 0xF
            if nibble > 9:
                digits = []
                break
            digits.append(str(nibble))
        if digits:
            candidate = float(f"1{digits[0]}{digits[1]}.{digits[2]}{digits[3]}")
            if 118.0 <= candidate <= 136.999:
                return round(candidate, 3)
    # BCD32, used for 8.33 kHz channels: every digit, four of them after
    # the point -- 0x01286050 is 128.6050, as a running 2024 gave for Centennial
    # Delivery. The digits were read one place to the right, as 286.050, and
    # the radio decoded as tuned to nothing.
    if 0 < packed <= 0xFFFFFFFF:
        digits = []
        for shift in (28, 24, 20, 16, 12, 8, 4, 0):
            nibble = (packed >> shift) & 0xF
            if nibble > 9:
                digits = []
                break
            digits.append(str(nibble))
        if len(digits) == 8:
            candidate_text = f"{digits[1]}{digits[2]}{digits[3]}.{digits[4]}{digits[5]}{digits[6]}"
            try:
                candidate = float(candidate_text)
            except ValueError:
                candidate = 0.0
            if 118.0 <= candidate <= 136.999:
                return round(candidate, 3)
    return 0.0


def decode_nav_frequency(raw) -> float:
    """A NAV receiver's frequency as MHz, whatever unit it came back in.

    ``decode_frequency`` knows only the COM airband; a NAV radio also
    covers the VOR/LOC band (108-117.95 MHz) and, where the aircraft has
    one, the NDB band below 2 MHz. Magnitude decides, as there.
    """
    if raw is None:
        return 0.0
    try:
        value = float(raw)
    except (TypeError, ValueError):
        return 0.0
    if not math.isfinite(value) or value <= 0:
        return 0.0
    # MHz already: NDB sits in 0.1-2.0 MHz and VOR/LOC in 108-118 MHz.
    if 0.1 <= value <= 2.0 or 108.0 <= value <= 118.0:
        return round(value, 4)
    # kHz.
    if 100.0 <= value <= 2_000.0 or 108_000.0 <= value <= 118_000.0:
        return round(value / 1000.0, 4)
    # Hz.
    if 100_000.0 <= value <= 2_000_000.0 \
            or 108_000_000.0 <= value <= 118_000_000.0:
        return round(value / 1_000_000.0, 4)
    # BCD16 for VOR/LOC (0x0800 -> 108.00 MHz, 0x1795 -> 117.95 MHz).
    packed = int(value)
    if 0x0800 <= packed <= 0x1795:
        digits = []
        for shift in (12, 8, 4, 0):
            nibble = (packed >> shift) & 0xF
            if nibble > 9:
                digits = []
                break
            digits.append(str(nibble))
        if digits:
            candidate = float(f"1{digits[0]}{digits[1]}.{digits[2]}{digits[3]}")
            if 108.0 <= candidate <= 118.0:
                return round(candidate, 4)
    # BCD fallback for COM-band values.
    return decode_frequency(raw)


def encode_bcd16(mhz: float) -> int:
    """A COM frequency as the packed BCD the older SimConnect events want.

    ``COM_RADIO_SET`` reads its parameter as four BCD nibbles with the leading
    ``1`` implied: 121.900 goes in as 0x2190. It is a 25 kHz world -- the last
    nibble only has room for one digit -- so an 8.33 channel has to go through
    the Hz event instead, and :func:`encode_hz` is what that one takes.
    """
    channel = round(float(mhz) * 1000.0)          # kHz
    digits = f"{channel:06d}"                     # e.g. "121900"
    if not digits.startswith("1"):
        return 0
    packed = 0
    for digit in digits[1:5]:                     # "2190"
        packed = (packed << 4) | int(digit)
    return packed


def encode_hz(mhz: float) -> int:
    """A COM frequency in whole Hz, for ``COM_RADIO_SET_HZ``.

    The newer event, and the only one that can express an 8.33 kHz channel.
    Tried first for that reason; the BCD one is the fallback for a simulator
    or an aircraft that does not have it.
    """
    return int(round(float(mhz) * 1_000_000.0))


def encode_bcd32(tenths_hz: float) -> int:
    """An ADF frequency in tenths of Hz (``kHz * 10000``) as packed BCD32.

    Every digit occupies its own nibble in ``ADF_COMPLETE_SET`` (no implied
    leading digit): 356.5 kHz (``3565000``) encodes as ``0x03565000`` and
    1234.5 kHz (``12345000``) encodes as ``0x12345000``.
    """
    packed = 0
    for digit in f"{int(round(float(tenths_hz))):08d}":
        packed = (packed << 4) | int(digit)
    return packed


def encode_squawk(code: str) -> int:
    """A transponder code as the BCD ``XPNDR_SET`` wants."""
    text = "".join(c for c in str(code) if c.isdigit())[:4].rjust(4, "0")
    if any(c not in "01234567" for c in text):
        return 0
    packed = 0
    for digit in text:
        packed = (packed << 4) | int(digit)
    return packed


def decode_squawk(raw) -> str:
    """Transponder code, from BCD or a plain integer.

    The variable is asked for as BCO16, so each of the value's nibbles is
    one digit of the code: 1200 comes back as 0x1200. A decimal reading
    first would call that 4608 -- which is also a legal-looking squawk,
    so the order matters and the packed reading wins. The plain-integer
    path is kept for a simulator that ignores the unit.
    """
    if raw is None:
        return "1200"
    try:
        fval = float(raw)
        if not math.isfinite(fval):
            return "1200"
        value = int(fval)
    except (TypeError, ValueError, OverflowError):
        return "1200"
    if 0 <= value <= 0xFFFF:
        digits = []
        for shift in (12, 8, 4, 0):
            nibble = (value >> shift) & 0xF
            if nibble > 7:
                digits = []
                break
            digits.append(str(nibble))
        if digits:
            return "".join(digits)
    if 0 <= value <= 7777:
        text = f"{value:04d}"
        if all(c in "01234567" for c in text):
            return text
    return "1200"


def _text(raw) -> str:
    if raw is None:
        return ""
    if isinstance(raw, bytes):
        return raw.decode("utf-8", errors="replace").strip("\x00 ").strip()
    return str(raw).strip("\x00 ").strip()


def _simvar_name(request_name: str) -> str:
    """The SimConnect variable a request-table name stands for.

    The request table's ``FUEL_TANK_CENTER_QUANTITY`` is the SDK's
    ``FUEL TANK CENTER QUANTITY``: underscores in the name are spaces in
    the variable. An ``:index`` tail is a real index, left as it is.
    """
    name, _, index = request_name.partition(":")
    spaced = name.replace("_", " ")
    return f"{spaced}:{index}" if index else spaced


# --------------------------------------------------------------------------
# SimConnect
# --------------------------------------------------------------------------

# Aircraft title fragments mapped to ICAO type designators. The sim reports a
# marketing title ("Boeing 737 MAX 8 Asobo"), not a type code, and the type is
# needed for the wake-turbulence suffix and the GA manufacturer callsign.
TITLE_TO_TYPE: tuple[tuple[str, str], ...] = (
    # MSFS 2024's own fleet first: specific model names before the broad
    # manufacturer/family fallbacks below. The broad "cub" in particular
    # must never turn a CubCrafters CC19 or Zlin Savage into a PA-18.
    ("nxcub", "CC19"), ("nx cub", "CC19"), ("xcub", "CC19"),
    ("x cub", "CC19"), ("savage cub", "SAVG"), ("zlin savage", "SAVG"),
    ("a330-743l", "A337"), ("beluga xl", "A337"),
    ("a330-200", "A332"), ("a330-300", "A333"),
    ("a321lr", "A21N"), ("a321 lr", "A21N"), ("a310", "A310"),
    ("a400m", "A400"), ("l-39", "L39"), ("at-802", "AT8T"),
    ("archer midnight", "MDNT"), ("midnight", "MDNT"),
    ("joby s4", "JAS4"), ("joby", "JAS4"),
    ("pitts special s1", "PTS1"), ("pitts special s2", "PTS2"),
    ("bell 407", "B407"), ("robinson r66", "R66"), ("r66", "R66"),
    ("robinson r22", "R22"), ("robinson r44", "R44"),
    ("s-64", "S64"), ("aircrane", "S64"), ("h225", "EC25"),
    ("s-76", "S76"), ("s 76", "S76"), ("s76", "S76"),
    ("ec135", "EC35"), ("ec-135", "EC35"), ("h135", "EC35"),
    ("as350", "AS50"), ("as-350", "AS50"), ("as 350", "AS50"),
    ("bell 206", "B06"), ("bell 412", "B412"),
    ("uh-1", "UH1"), ("uh 1", "UH1"), ("huey", "UH1"),
    ("ch47", "H47"), ("ch-47", "H47"), ("chinook", "H47"),
    ("bell 47j", "B47J"), ("47j ranger", "B47J"),
    ("bell 47", "B47G"),
    ("westland scout", "SCOU"), ("westland wasp", "WASP"),
    ("f/a-18e", "F18S"), ("fa-18e", "F18S"), ("super hornet", "F18S"),
    ("corvalis", "C400"), ("cessna 400", "C400"),
    ("dhc-2", "DHC2"),("beaver", "DHC2"),
    ("dhc-6", "DHC6"),("twin otter", "DHC6"),
    ("dc-3", "DC3"),("douglas dc-3", "DC3"),
    ("a-10", "A10"),("thunderbolt", "A10"),
    ("p-51", "P51"),("t-6 texan", "T6"),("t-6", "T6"),
    ("g-21", "G21"),("goose", "G21"),
    ("vl-3", "VL3"),("vl3", "VL3"),("dr400", "DR40"),("dr-400", "DR40"),
    ("737 max 8", "B38M"), ("737 max", "B38M"), ("737-800", "B738"),
    ("737-700", "B737"), ("737-900", "B739"), ("737", "B738"),
    ("747-8", "B748"), ("747", "B744"),
    ("757", "B752"), ("767", "B763"),
    ("777-300", "B77W"), ("777-200", "B772"), ("777", "B77W"),
    ("787-10", "B78X"), ("787-9", "B789"), ("787-8", "B788"), ("787", "B789"),
    ("a319", "A319"), ("a320neo", "A20N"), ("a320", "A320"), ("a321neo", "A21N"),
    ("a321", "A321"), ("a330", "A333"), ("a340", "A343"), ("a350", "A359"),
    ("a380", "A388"),
    ("crj 700", "CRJ7"), ("crj 900", "CRJ9"), ("crj 550", "CRJ5"), ("crj", "CRJ7"),
    ("e170", "E170"), ("e175", "E75L"), ("e190", "E190"), ("e195", "E195"),
    ("embraer 175", "E75L"), ("embraer 190", "E190"),
    ("ornithopter", "ORNI"), ("pelican", "PELI"),
    ("hot air balloon", "BALL"), ("hotairballoon", "BALL"),
    ("skyship 600", "SHIP"), ("skyship600", "SHIP"), ("blimp", "SHIP"),
    ("magni m24", "M24"), ("magni", "M24"), ("gyrocopter", "M24"),
    ("rotodyne", "ROTO"), ("darkstar", "DKST"),
    ("x-15", "X15"), ("space shuttle", "STS"), ("orbiter", "STS"),
    ("x-30", "X30"), ("b2707", "B2707"), ("2707", "B2707"),
    ("ask 21", "ASK21"), ("ask21", "ASK21"), ("as21", "AS21"),
    ("dg-1001", "DG1T"), ("dg1001", "DG1T"), ("ls8", "LS8"),
    ("s12g", "S12G"), ("stemme", "S12G"), ("taurus", "TAUR"),
    ("merlin", "AW10"), ("aw101", "AW10"), ("s-61", "S61"),
    ("ch-53", "CH53"), ("s-97", "S97"),
    ("atr 42", "AT43"), ("atr42", "AT43"), ("atr 72", "AT76"),
    ("atr72", "AT76"), ("atr-", "AT76"), ("atr ", "AT76"),
    ("dash 8", "DH8D"), ("q400", "DH8D"),
    ("cessna 152", "C152"), ("cessna 172", "C172"), ("152", "C152"),
    ("172", "C172"), ("182", "C182"), ("208", "C208"), ("caravan", "C208"),
    ("citation cj4", "C25C"), ("citation longitude", "C700"), ("citation", "C25C"),
    ("cirrus sr22", "SR22"), ("sr22", "SR22"), ("sr20", "SR20"),
    ("tbm 930", "TBM9"), ("tbm", "TBM9"),
    ("pilatus pc-12", "PC12"), ("pc-12", "PC12"), ("pc-6", "PC6T"),
    ("king air c90", "BE9L"), ("c90 gtx", "BE9L"), ("c90", "BE9L"),
    ("king air 350", "B350"), ("350i", "B350"), ("king air", "B350"), ("baron", "BE58"), ("bonanza", "BE36"),
    ("da40", "DA40"), ("da62", "DA62"), ("diamond da40", "DA40"),
    ("bonanza g36", "BE36"), ("longitude", "C700"),
    ("cub", "PA18"), ("arrow", "P28R"), ("archer", "P28A"),
    ("piper", "P28A"),
    ("mooney", "M20P"), ("husky", "BL8"), ("icon a5", "A5"),
    ("vision jet", "SF50"), ("sf50", "SF50"),
    ("global 7500", "GL7T"), ("longitude", "C700"),
    ("h125", "AS50"), ("guimbal cabri", "CBRI"), ("cabri", "CBRI"),
    ("g2ca", "CBRI"), ("h145", "EC45"),
    # Powered lift and STOVL add-ons: most report a marketing title or
    # a long model string rather than the ICAO designator.
    ("mv-22", "V22"), ("cv-22", "V22"), ("v-22", "V22"), ("osprey", "V22"),
    ("aw609", "A609"), ("aw-609", "A609"),
    ("av-8", "AV8B"), ("harrier", "HAR"), ("f-35", "F35"), ("f35", "F35"),
)


def type_from_title(title: str, model: str = "") -> str:
    """Best-effort ICAO type designator from the sim's aircraft title."""
    from ..atc.aircraft_class import canonical_type

    text = f"{title} {model}".lower()
    for fragment, code in TITLE_TO_TYPE:
        if fragment in text:
            return canonical_type(code)
    return ""


# Engines two through sixteen's own gauges, levers and switches: the
# variable names are engine one's with the :1 index slid, and the
# answers land under the state's engN_ fields. Both sims index their
# engine variables to sixteen -- the MSFS SDK raised its maximum of
# four to sixteen in 0.24.5, and X-Plane 12's engine arrays are [16].
# NUMBER_OF_ENGINES is then the roster read() believes, because an
# out-of-range index on SimConnect still answers -- a phantom zero or
# a phantom False that must never read as a third engine on a twin --
# and it is also the ceiling the slow rotation asks for, so a single
# never pays for fifteen engines' worth of asks (see _slow_for).
_PER_ENGINE_VARS: tuple[tuple[str, str, str], ...] = (
    ("ENG_TORQUE:{i}", "eng{i}_torque_nm", "ftpds_nm"),
    ("ENG_TORQUE_PERCENT:{i}", "eng{i}_torque_pct", "pct_wide"),
    ("TURB_ENG_ITT:{i}", "eng{i}_itt_c", "rankine_c"),
    ("TURB_ENG_N1:{i}", "eng{i}_n1_pct", "raw"),
    ("TURB_ENG_N2:{i}", "eng{i}_n2_pct", "raw"),
    ("GENERAL_ENG_RPM:{i}", "eng{i}_rpm", "raw"),
    ("GENERAL_ENG_THROTTLE_LEVER_POSITION:{i}", "eng{i}_throttle_pct",
     "throttle"),
    ("GENERAL_ENG_MIXTURE_LEVER_POSITION:{i}", "eng{i}_mixture_pct",
     "raw"),
    ("GENERAL_ENG_PROPELLER_LEVER_POSITION:{i}", "eng{i}_prop_pct", "raw"),
    ("TURB_ENG_CONDITION_LEVER_POSITION:{i}", "eng{i}_condition_pct",
     "condition"),
    ("GENERAL_ENG_COMBUSTION:{i}", "eng{i}_combustion", "bool"),
    ("GENERAL_ENG_FUEL_PUMP_SWITCH:{i}", "eng{i}_fuel_pump_on", "bool"),
    ("GENERAL_ENG_GENERATOR_SWITCH:{i}", "eng{i}_generator_on", "bool"),
    ("GENERAL_ENG_MASTER_ALTERNATOR:{i}", "eng{i}_alternator_on", "bool"),
    ("TURB_ENG_IGNITION_SWITCH:{i}", "eng{i}_ignition_on", "bool"),
    ("GENERAL_ENG_OIL_PRESSURE:{i}", "eng{i}_oil_pressure_psi", "raw"),
    ("BLEED_AIR_ENGINE:{i}", "eng{i}_bleed_air_on", "bool"),
    ("FUEL_TANK_SELECTOR:{i}", "eng{i}_fuel_selector", "int"),
    # The magneto switches: the key position is derived from the
    # pair, the way magneto_pos is for engines one and two.
    ("RECIP_ENG_LEFT_MAGNETO:{i}", "magneto{i}_left", "bool"),
    ("RECIP_ENG_RIGHT_MAGNETO:{i}", "magneto{i}_right", "bool"),
)

_PER_ENGINE_REQUESTS: tuple[tuple[str, str, str, str], ...] = tuple(
    (name.format(i=i), attr.format(i=i), kind, "slow")
    for i in range(2, 17)
    for name, attr, kind in _PER_ENGINE_VARS)

# The per-engine attribute names the count gate Nones for slots the
# roster does not carry: every attribute the generated table lands,
# still holding its {i}, plus the key position derived from the
# magneto pair.
_PER_ENGINE_ATTRS = tuple(
    dict.fromkeys(
        [attr for _name, attr, _kind in _PER_ENGINE_VARS]
        + ["eng{i}_magneto_pos"]))

# An attribute in the slow pool that belongs to a numbered engine
# past the first (eng5_n1_pct, magneto7_left): how many engines it
# wants the roster to have before it is worth asking.
_ENGINE_ATTR = re.compile(
    r"^(?:eng(\d+)_|magneto(\d+)_(?:left|right))")


@serialized_methods(
    "connect", "read_now", "read",
    "set_com", "pushback", "pushback_stop", "swap_com", "set_nav",
    "set_adf", "set_squawk", "set_variable", "_send", "loaded_flight_plan",
    "request_flight_plan", "flight_plan_reply", "load_fms_plan",
    "fuel_tanks", "set_fuel", "gpu", "set_wasm_bridge",
    "set_input_event_bridge", "execute_rpn", "close")
class SimConnectSource:
    """Reads aircraft state from Microsoft Flight Simulator over SimConnect."""

    # The study-level add-on the loaded aeroplane belongs to, as
    # models.py names it. Class-level so tests that build the object
    # by hand still take the stock path; __init__ keeps the same value.
    _model = ""
    _wasm_bridge = None
    _input_event_bridge = None
    capabilities = sim_capabilities("simconnect")

    def set_wasm_bridge(self, bridge) -> None:
        """Attach optional MeridianWasmBridge for 8.33 kHz standby and L:/RPN fallback."""
        self._wasm_bridge = bridge

    def set_input_event_bridge(self, bridge) -> None:
        """Attach optional InputEventBridge for MSFS 2024 B: input events."""
        self._input_event_bridge = bridge

    def execute_rpn(self, code: str) -> bool:
        """Execute MSFS RPN calculator code through the WASM bridge if connected."""
        wasm = getattr(self, "_wasm_bridge", None)
        if wasm is not None and getattr(wasm, "available", False):
            return bool(wasm.execute_rpn(code))
        return False

    def release_overrides(self) -> None:
        """No persistent joystick override flags on SimConnect."""
        return

    # Variable name, attribute, the unit the wrapper actually returns, and how
    # often it is worth asking.
    #
    # The units are declared here rather than guessed from the value, because
    # guessing is not safe. SimConnect's native unit for a heading is radians
    # and for a position is degrees, and a longitude of 2.38 (Paris) is a
    # perfectly plausible radian value as well as a real longitude -- a
    # heuristic that converts it puts the aircraft in the Pacific. Every unit
    # below is taken from the wrapper's own request table.
    #
    #   deg    degrees already, only wrapped into 0-360
    #   rad    radians, converted to degrees
    #   raw    a number used as-is (feet, knots, feet/minute, millibars ...)
    #
    # The last column is the tier, and it is what makes the panel keep up.
    # The wrapper does one blocking round trip per variable -- it clears the
    # cached value, sends a request, and sleeps until the answer arrives --
    # so asking for all thirty-five costs about half a second, and a
    # situation loop that wants to run four times a second instead ran twice
    # a second with two seconds of lag behind it.
    #
    # So only the things that actually move are asked for every time. The
    # aircraft's title does not change four times a second; neither does the
    # parking brake, the ambient temperature or the flight number. Those are
    # rotated a few per pass, which keeps every one of them within a second
    # or so of the truth at a fraction of the cost.
    #
    #   fast   every read: position, motion, and the radio you are on
    #   slow   a few per read, in rotation
    REQUESTS: tuple[tuple[str, str, str, str], ...] = (
        ("PLANE_LATITUDE", "latitude", "raw", "fast"),            # Degrees
        ("PLANE_LONGITUDE", "longitude", "raw", "fast"),          # Degrees
        ("PLANE_ALTITUDE", "altitude_ft", "raw", "fast"),         # Feet
        ("INDICATED_ALTITUDE", "indicated_altitude_ft", "raw", "slow"),
        ("PLANE_ALT_ABOVE_GROUND", "altitude_agl_ft", "raw", "fast"),
        ("PLANE_HEADING_DEGREES_TRUE", "heading_true", "rad", "fast"),
        ("PLANE_HEADING_DEGREES_MAGNETIC", "heading_magnetic", "rad", "slow"),
        ("GPS_GROUND_TRUE_TRACK", "track_true", "rad", "slow"),
        ("GROUND_VELOCITY", "ground_speed_kt", "raw", "fast"),    # Knots
        ("AIRSPEED_INDICATED", "indicated_airspeed_kt", "raw", "fast"),
        ("AIRSPEED_TRUE", "true_airspeed_kt", "raw", "slow"),
        ("VERTICAL_SPEED", "vertical_speed_fpm", "raw", "fast"),  # feet/minute
        ("SIM_ON_GROUND", "on_ground", "bool", "fast"),
        ("COM_ACTIVE_FREQUENCY:1", "com1_active", "freq", "fast"),    # MHz
        ("COM_STANDBY_FREQUENCY:1", "com1_standby", "freq", "slow"),
        ("COM_ACTIVE_FREQUENCY:2", "com2_active", "freq", "slow"),
        ("COM_STANDBY_FREQUENCY:2", "com2_standby", "freq", "slow"),
        ("COM_RECEIVE_ALL", "com2_receive", "bool", "slow"),
        ("TRANSPONDER_CODE:1", "transponder_code", "squawk", "slow"),  # BCO16
        ("ATC_ID", "callsign", "text", "slow"),
        ("ATC_AIRLINE", "airline", "text", "slow"),
        ("ATC_FLIGHT_NUMBER", "flight_number", "text", "slow"),
        ("ATC_MODEL", "type_code", "text", "slow"),
        ("TITLE", "title", "text", "slow"),
        ("GENERAL_ENG_COMBUSTION:1", "engines_running", "bool", "slow"),
        ("BRAKE_PARKING_POSITION", "parking_brake", "bool", "slow"),
        ("GEAR_HANDLE_POSITION", "gear_down", "bool", "slow"),
        # Conventional or tricycle gear, for the taxi handling the FO
        # flies (meridianatc.atc.tailwheel). A model that does not answer
        # it leaves the field None, not False.
        ("IS_TAIL_DRAGGER", "tail_dragger", "bool", "slow"),
        # SURFACE TYPE beneath the aircraft (0 concrete, 1 grass,
        # 2 water, ...); on the ground over water the airframe has to
        # be built for water -- a float or a hull.
        ("SURFACE_TYPE", "surface_type", "int", "slow"),
        ("WATER_RUDDER_HANDLE_POSITION", "water_rudder_down", "bool", "slow"),
        ("FLAPS_HANDLE_INDEX", "flaps_index", "int", "slow"),
        ("FLAPS_NUM_HANDLE_POSITIONS", "flaps_detents", "int", "slow"),
        # For the crew rather than for the controller. Both are standard
        # variables present on nearly every aircraft; one that does not model
        # a seatbelt sign simply reports it off for the whole flight, which
        # is what meridianatc.atc.crew allows for.
        ("CABIN_SEATBELTS_ALERT_SWITCH", "seatbelt_sign", "bool", "slow"),
        ("LIGHT_BEACON", "beacon_light", "bool", "slow"),
        # The model's class, for the first officer: it does not change in a
        # flight, so it rides the slow rotation like the title.
        ("ENGINE_TYPE", "engine_type", "int", "slow"),
        ("NUMBER_OF_ENGINES", "engine_count", "int", "slow"),
        ("CATEGORY", "category", "text", "slow"),
        # What the first officer checks a checklist answer against. Slow:
        # with these the rotation is about three seconds round, which is
        # why a value is read again on its own (read_now) before the first
        # officer says it disagrees.
        ("LIGHT_LANDING", "landing_light", "bool", "slow"),
        ("LIGHT_TAXI", "taxi_light", "bool", "slow"),
        ("LIGHT_NAV", "nav_light", "bool", "slow"),
        ("LIGHT_STROBE", "strobe_light", "bool", "slow"),
        ("KOHLSMAN_SETTING_MB", "kohlsman_hpa", "raw", "slow"),      # Millibars
        ("FUEL_TANK_SELECTOR:1", "fuel_selector", "int", "slow"),    # Enum
        ("GENERAL_ENG_MIXTURE_LEVER_POSITION:1", "mixture_pct", "raw", "slow"),
        ("GENERAL_ENG_PROPELLER_LEVER_POSITION:1", "prop_pct", "raw", "slow"),
        ("AUTOPILOT_MASTER", "autopilot", "bool", "slow"),
        ("GPS_DRIVES_NAV1", "gps_drives_nav1", "bool", "slow"),
        # The level-change mode's own status, for the first officer's
        # probe: X-Plane reads the same fact back as
        # ``control:speed_status``, and the probe asks for it under that
        # name on either simulator. Fast, not slow -- the probe gives
        # the mode two seconds to show engaged, and a slow rotation's
        # three-second answer would refuse a mode that engaged on time.
        ("AUTOPILOT_FLIGHT_LEVEL_CHANGE", "control:speed_status",
         "bool", "fast"),
        ("PITOT_HEAT", "pitot_heat", "bool", "slow"),
        ("FUEL_TOTAL_QUANTITY", "fuel_total_gal", "raw", "slow"),    # Gallons
        ("SPOILERS_ARMED", "spoilers_armed", "bool", "slow"),
        ("AVIONICS_MASTER_SWITCH", "avionics_master", "bool", "slow"),
        ("ELECTRICAL_MASTER_BATTERY", "battery_master", "bool", "slow"),
        # Whether the radio has power, for the controller rather than the
        # crew (Engine.radio_powered): COM STATUS is 0 working, 1 not fitted,
        # 2 no electricity, 3 failed; the main bus is the second opinion.
        ("COM_STATUS:1", "com1_status", "int", "slow"),
        ("ELECTRICAL_MAIN_BUS_VOLTAGE", "main_bus_volts", "raw", "slow"),
        # Not in the wrapper's table: defined by define_our_variables.
        ("TRANSPONDER_STATE:1", "transponder_state", "int", "slow"),
        ("DESIGN_TAKEOFF_SPEED", "design_takeoff_kt", "raw", "slow"),
        ("DESIGN_SPEED_MIN_ROTATION", "min_rotation_kt", "raw", "slow"),
        # The model's own performance figures (MSFS "Design Performance"
        # variables). They are the aeroplane's, not a class's: where a
        # model declares them the first officer's targets come from here,
        # and where it does not they stay zero and the class stands.
        # Speeds come back in the wrapper's feet-per-second and are
        # converted; the rest are already in the unit wanted. UNVERIFIED
        # on a running 2024: not every add-on publishes them.
        ("ESTIMATED_CRUISE_SPEED", "estimated_cruise_kt", "fps_kt",
         "slow"),
        ("TYPICAL_DESCENT_RATE", "typical_descent_fpm", "raw", "slow"),
        ("DESIGN_SPEED_VS0", "design_vs0_kt", "fps_kt", "slow"),
        ("DESIGN_SPEED_VS1", "design_vs1_kt", "fps_kt", "slow"),
        ("DESIGN_SPEED_VC", "design_vc_kt", "fps_kt", "slow"),
        ("MIN_DRAG_VELOCITY", "min_drag_kt", "fps_kt", "slow"),
        ("AIRSPEED_BARBER_POLE", "barber_pole_kt", "raw", "slow"),
        ("BARBER_POLE_MACH", "barber_pole_mach", "raw", "slow"),
        ("MACH_MAX_OPERATE", "mach_max_operate", "raw", "slow"),
        # MSFS does not expose aircraft.cfg's ui_certified_ceiling as a
        # SimVar. The SDK's operational equivalent is DESIGN CRUISE ALT:
        # flight_model.cfg's cruise_alt, which the simulator's own ATC and
        # flight planner use as the aircraft's maximum cruise altitude.
        ("DESIGN_CRUISE_ALT", "design_cruise_alt_ft", "raw", "slow"),
        ("TOTAL_WEIGHT", "total_weight_lb", "raw", "slow"),
        ("MAX_GROSS_WEIGHT", "max_gross_weight_lb", "raw", "slow"),
        ("ATC_HEAVY", "atc_heavy", "bool", "slow"),
        ("ATC_SUGGESTED_MIN_RWY_TAKEOFF", "suggested_runway_takeoff_ft",
         "raw", "slow"),
        ("ATC_SUGGESTED_MIN_RWY_LANDING", "suggested_runway_landing_ft",
         "raw", "slow"),
        # Rotorcraft: torque for the collective limit, lateral trim for
        # the wings-level hover. "Percent scalar 16K" and "Percent Over
        # 100" are the kinds _convert's pct rule already knows.
        # UNVERIFIED on a running 2024.
        ("ENG_TORQUE_PERCENT:1", "eng_torque_pct", "pct_wide", "slow"),
        # Powered-lift nacelle/tilt position as the 0..1 travel X-Plane
        # publishes under thrust_vector_ratio. EX1 is 0 at the minimum
        # tilt and 1 at the maximum, not signed around vertical.
        ("ENG_TILT_PITCH_PERCENT_EX1:1", "thrust_vector_ratio", "raw", "slow"),
        # The same torque as an absolute, ft-lbs of shaft against the
        # type's published ceiling for the models whose red line is the
        # gauge's paint rather than a number the sim can read back.
        ("ENG_TORQUE:1", "eng_torque_nm", "ftpds_nm", "slow"),
        # The engine watch's instruments (atc.powerplant): the
        # gas-producer/fan and power-turbine per cent, the turbine
        # temperature, and the piston crankshaft RPM. All "raw" because
        # every one of them can honestly exceed 100 per cent (a 105%
        # Ng, an ITT in hundreds of Celsius, an RPM in thousands).
        ("TURB_ENG_N1:1", "eng_n1_pct", "raw", "slow"),
        ("TURB_ENG_N2:1", "eng_n2_pct", "raw", "slow"),
        ("TURB_ENG_ITT:1", "eng_itt_c", "rankine_c", "slow"),
        ("GENERAL_ENG_RPM:1", "eng_rpm", "raw", "slow"),
        # The turboprop's third lever: cut-off / low idle / high idle as
        # the enum's three stops, scaled onto the percent the rest of the
        # cockpit speaks. Only meaningful on turboprops -- and only where
        # the model publishes it at all: engines.cfg types whose mixture
        # controls are not disabled carry the lever on the mixture axis
        # instead, which read() then answers it with.
        ("TURB_ENG_CONDITION_LEVER_POSITION:1", "condition_pct",
         "condition", "slow"),
        # The cooling watch's instruments: engine one's cylinder-head
        # and oil temperatures, and where its cowl flap is, per cent
        # open. A model without cowl flaps never reports the last one;
        # the field joins state.unavailable and the watch stands down.
        ("RECIP_ENG_CYLINDER_HEAD_TEMPERATURE:1", "eng_cht_c", "raw",
         "slow"),
        ("GENERAL_ENG_OIL_TEMPERATURE:1", "eng_oil_temp_c", "rankine_c", "slow"),
        ("RECIP_ENG_COWL_FLAP_POSITION:1", "eng_cowl_pct", "pct", "slow"),
        ("ROTOR_LATERAL_TRIM_PCT", "rotor_lateral_trim_pct", "pct",
         "slow"),
        # The fixed-wing trims: what a trim write reads back as and what
        # a "set for takeoff" checklist answer is checked against. Each
        # is per cent of the trim's own travel; the pitch convention is
        # nose-down negative, nose-up positive, on either simulator. The
        # wrapper's own table asks for them in "Percent over 100", so the
        # answer arrives a hundred times small -- hence "pct_ratio".
        ("ELEVATOR_TRIM_PCT", "elevator_trim_pct", "pct_ratio", "slow"),
        ("AILERON_TRIM_PCT", "aileron_trim_pct", "pct_ratio", "slow"),
        ("RUDDER_TRIM_PCT", "rudder_trim_pct", "pct_ratio", "slow"),
        # Independent surface positions and cockpit input positions for
        # the free-and-correct control check. MSFS/FSX positive surface
        # travel is surface-up for elevator and ailerons, so those two
        # are inverted into the state's trailing-edge-down convention;
        # rudder positive is already trailing-edge right. These are the
        # SDK's own replacements for input-only AILERON POSITION.
        ("AILERON LEFT DEFLECTION", "left_aileron_deflection_deg", "signed_rad_flip", "fast"),
        ("AILERON RIGHT DEFLECTION", "right_aileron_deflection_deg", "signed_rad_flip", "fast"),
        ("ELEVATOR DEFLECTION", "elevator_deflection_deg", "signed_rad_flip", "fast"),
        ("RUDDER DEFLECTION", "rudder_deflection_deg", "signed_rad", "fast"),
        ("YOKE X POSITION", "control_roll_ratio", "axis16k", "fast"),
        ("YOKE Y POSITION", "control_pitch_ratio", "axis16k", "fast"),
        ("RUDDER PEDAL POSITION", "control_yaw_ratio", "axis16k", "fast"),
        # The callouts. The bank every read, because "bank" is about a
        # moment; the needles and the selected speed in the rotation, a
        # needle coming alive being worth a second or two of lag.
        ("PLANE_BANK_DEGREES", "bank_deg", "signed_rad_flip", "fast"),
        # The autonomous envelope protection (atc/autonomous/x_the_load):
        # the load factor every read like the bank -- a G excursion is
        # also about a moment -- and the pitch attitude with it, which
        # the rotation and the go-around aim at. The autopilot's own
        # bank limit rides the slow rotation: it is read back after the
        # FO sets it, not chased.
        ("G_FORCE", "g_force", "raw", "fast"),
        ("PLANE_PITCH_DEGREES", "pitch_deg", "signed_rad_flip", "fast"),
        ("AUTOPILOT_MAX_BANK", "ap_max_bank_deg", "signed_rad", "slow"),
        # The stall watch's (atc/autonomous/x_the_stall): the horn where
        # the model wires one, and the angle of attack against the angle
        # the book says the warning sounds at. Signed like the pitch --
        # a negative alpha is a reading, not a wrap.
        ("STALL_WARNING", "stall_warning", "bool", "fast"),
        ("INCIDENCE_ALPHA", "aoa_deg", "signed_rad", "fast"),
        ("STALL_ALPHA", "stall_aoa_deg", "signed_rad", "slow"),
        ("NAV_HAS_LOCALIZER:1", "nav1_has_localizer", "bool", "slow"),
        ("NAV_CDI:1", "nav1_cdi", "raw", "slow"),
        ("NAV_HAS_GLIDE_SLOPE:1", "nav1_has_glideslope", "bool", "slow"),
        ("NAV_GSI:1", "nav1_gsi", "raw", "slow"),
        ("NAV_ACTIVE_FREQUENCY:1", "nav1_freq", "navfreq", "slow"),
        ("AUTOPILOT_AIRSPEED_HOLD_VAR", "ap_airspeed_kt", "raw", "slow"),
        ("AUTOPILOT_ALTITUDE_LOCK_VAR:1", "ap_altitude_ft", "raw", "slow"),
        ("AUTOPILOT_HEADING_LOCK_DIR", "ap_heading_deg", "raw", "slow"),
        # Whether an autothrottle is actually driving the levers -- the
        # FO's throttle servo checks it before touching them, and the
        # managed engage arms the AT only while this reads false.
        ("AUTOTHROTTLE_ACTIVE", "autothrottle", "bool", "slow"),
        # The notices: power, and the fuel either side and by weight.
        ("GENERAL_ENG_THROTTLE_LEVER_POSITION:1", "throttle_pct", "throttle", "slow"),
        ("FUEL_LEFT_QUANTITY", "fuel_left_gal", "raw", "slow"),     # Gallons
        ("FUEL_RIGHT_QUANTITY", "fuel_right_gal", "raw", "slow"),   # Gallons
        ("FUEL_TOTAL_QUANTITY_WEIGHT", "fuel_total_lb", "raw", "slow"),  # lb
        # What the tanks can hold and what of that cannot be used, for
        # the turnaround's refuelling and the FO's reserve calculation.
        # NEW FUEL SYSTEM distinguishes the 2024 [FUEL_SYSTEM] models --
        # whose tank variables are model-named -- from the legacy [FUEL]
        # ones, which these names still reach. UNVERIFIED on a running
        # 2024 for models that publish neither.
        ("FUEL_TOTAL_CAPACITY", "fuel_capacity_gal", "raw", "slow"),  # Gallons
        ("UNUSABLE_FUEL_QUANTITY", "fuel_unusable_gal", "raw", "slow"),  # Gallons
        ("NEW_FUEL_SYSTEM", "new_fuel_system", "bool", "slow"),
        ("ESTIMATED_FUEL_FLOW", "est_fuel_flow_pph", "raw", "slow"),  # lb/h
        ("AIRSPEED_MACH", "airspeed_mach", "raw", "slow"),
        # Combustion per engine past the first, for the engine-out
        # detection a single engines_running flag cannot do on a twin:
        # engines two through sixteen ride the generated per-engine
        # table below.
        # The helicopter's own instruments (MSFS 2024 Helicopter
        # Variables). Slow like the rest of the configuration: the
        # autonomous rotorcraft controller reads them on demand
        # (read_now), and a checklist check can wait a few seconds.
        # Most are the wrapper's own HelicopterSpecificData entries;
        # OUR_VARIABLES adds the four it does not have.
        ("COLLECTIVE_POSITION", "collective_position", "pct", "slow"),
        ("ROTOR_RPM_PCT", "rotor_rpm_pct", "pct_wide", "slow"),
        ("NUM_OF_MAIN_ROTORS", "num_main_rotors", "int", "slow"),
        ("TAIL_ROTOR_PEDAL_POSITION", "tail_rotor_pedal_position", "pct",
         "slow"),
        ("ROTOR_BRAKE_ACTIVE", "rotor_brake_active", "bool", "slow"),
        ("ROTOR_BRAKE_HANDLE_POS", "rotor_brake_handle_pos", "pct", "slow"),
        ("ROTOR_BRAKE_AVAILABLE", "rotor_brake_available", "bool", "slow"),
        ("ROTOR_CLUTCH_ACTIVE", "rotor_clutch_active", "bool", "slow"),
        ("ROTOR_GOV_TARGET_PCT:1", "rotor_gov_target_pct", "pct", "slow"),
        ("ROTOR_GOV_ACTIVE:1", "rotor_governor_on", "bool", "slow"),
        ("AMBIENT_WIND_DIRECTION", "ambient_wind_direction", "deg", "slow"),
        ("AMBIENT_WIND_VELOCITY", "ambient_wind_velocity", "raw", "slow"),  # Knots
        ("AMBIENT_TEMPERATURE", "ambient_temperature_c", "raw", "slow"),    # Celsius
        ("AMBIENT_VISIBILITY", "ambient_visibility_m", "raw", "slow"),      # Meters
        ("SEA_LEVEL_PRESSURE", "sea_level_pressure_hpa", "raw", "slow"),    # Millibars
        # What the airframe is in: cloud and precipitation flags, the ice
        # it has accreted, and TAT -- the figure icing decisions are made
        # on, since it is warmer than ambient at speed.
        ("AMBIENT_IN_CLOUD", "ambient_in_cloud", "bool", "slow"),
        ("AMBIENT_PRECIP_STATE", "ambient_precip_state", "int", "slow"),
        ("AMBIENT_PRECIP_RATE", "ambient_precip_rate_mmh", "raw", "slow"),
        ("STRUCTURAL_ICE_PCT", "structural_ice_pct", "pct", "slow"),
        ("TOTAL_AIR_TEMPERATURE", "total_air_temperature_c", "raw", "slow"),
        # World-frame vertical wind in m/s, requested as knots by the batch
        # definition's conversion below: honest updraft evidence, unlike the
        # aircraft-axes component that pitch attitude contaminates.
        ("AMBIENT_WIND_Y", "ambient_wind_y_kt", "ms_kt", "slow"),
        # The wind in the aeroplane's axes, knots: gust, crosswind and
        # airflow evidence, but not a clean world-vertical downdraft.
        ("AIRCRAFT_WIND_X", "aircraft_wind_x_kt", "raw", "slow"),
        ("AIRCRAFT_WIND_Y", "aircraft_wind_y_kt", "raw", "slow"),
        ("AIRCRAFT_WIND_Z", "aircraft_wind_z_kt", "raw", "slow"),
        # Meters on the wire, feet in the state.
        ("PRESSURE_ALTITUDE", "pressure_altitude_ft", "m_ft", "slow"),
        # The tug: whether the stand can push at all, whether one has been
        # asked for and is still coming, and whether it is on the
        # nosewheel. The autonomous pushback reads all three because the
        # request event is a toggle -- a second one while the tug is still
        # coming cancels it, so whether to send another has to be read
        # rather than guessed from how long it has been quiet.
        ("PUSHBACK_AVAILABLE", "pushback_available", "bool", "slow"),
        ("PUSHBACK_WAIT", "pushback_wait", "bool", "slow"),
        ("PUSHBACK_ATTACHED", "pushback_attached", "bool", "slow"),
        # Straight/left/right while the stock pushback is active, 3 when
        # it is off. This is the positive evidence that lets the guided
        # tug heading stop before a correction would retrigger a cancelled
        # push; it is fast because a half-second-old answer is what the
        # steering loop closes on.
        ("PUSHBACK_STATE", "pushback_state", "int", "fast"),
        # The simulator's own clock: seconds since Zulu and local
        # midnight. Everything time-of-day -- the greeting's hour, the
        # spawn rhythm, apt.dat flow windows, noise abatement -- keeps
        # the field's time rather than the host PC's.
        ("ZULU TIME", "zulu_time_sec", "raw", "fast"),
        ("LOCAL TIME", "local_time_sec", "raw", "fast"),
        # The rest of the cockpit the checklists name (the same fields
        # the X-Plane source fills from datarefs): keys and switches
        # per engine first, gauges, doors, brakes, de-ice, the APU,
        # bleeds, hydraulics, the cabin and the minimums bug. A model
        # that never answers one keeps its None after a few silent
        # passes -- and a check against None is agreement, so an
        # unmodelled system can never fail an item.
        ("GENERAL_ENG_FUEL_PUMP_SWITCH:1", "fuel_pump_on", "bool", "slow"),
        ("GENERAL_ENG_GENERATOR_SWITCH:1", "generator_on", "bool", "slow"),
        # The piston alternators' own switch name -- the jets read it
        # as the generator's above.
        ("GENERAL_ENG_MASTER_ALTERNATOR:1", "alternator_on", "bool", "slow"),
        # The magneto keys as their two switches; magneto_pos is
        # derived from them (off/left/right/both plus start while the
        # starter cranks), the enum X-Plane's ignition_key answers.
        # Engine two's pair and every later engine's come from the
        # generated per-engine table.
        ("RECIP_ENG_LEFT_MAGNETO:1", "magneto1_left", "bool", "slow"),
        ("RECIP_ENG_RIGHT_MAGNETO:1", "magneto1_right", "bool", "slow"),
        ("GENERAL_ENG_STARTER_ACTIVE:1", "starter_active", "bool", "slow"),
        # The turbine start/ignition switches: on or off, not the
        # piston key's five stops.
        ("TURB_ENG_IGNITION_SWITCH:1", "ignition_on", "bool", "slow"),
        ("GENERAL_ENG_OIL_PRESSURE:1", "oil_pressure_psi", "raw", "slow"),
        # Carb heat rides the piston engine's anti-ice position -- the
        # channel a 172's carb-heat knob writes. Percent over 100.
        ("GENERAL_ENG_ANTI_ICE_POSITION:1", "carb_heat_pct", "bool_pct", "slow"),
        ("ENG_FUEL_FLOW_PPH:1", "eng_fuel_flow_pph", "raw", "slow"),
        ("SUCTION_PRESSURE", "suction_inhg", "raw", "slow"),   # inHg
        ("ELECTRICAL_BATTERY_BUS_AMPS", "battery_amps", "raw", "slow"),
        # Every exit's open percent; the doors item checks the max.
        ("EXIT_OPEN:1", "exit1_open_pct", "pct", "slow"),
        ("EXIT_OPEN:2", "exit2_open_pct", "pct", "slow"),
        ("EXIT_OPEN:3", "exit3_open_pct", "pct", "slow"),
        ("EXIT_OPEN:4", "exit4_open_pct", "pct", "slow"),
        ("BRAKE_LEFT_POSITION", "brake_left_pct", "pct", "slow"),
        ("BRAKE_RIGHT_POSITION", "brake_right_pct", "pct", "slow"),
        ("AUTOPILOT_YAW_DAMPER", "yaw_damper_on", "bool", "slow"),
        ("ANTISKID_BRAKES_ACTIVE", "antiskid_on", "bool", "slow"),
        ("AUTO_BRAKE_SWITCH_CB", "autobrake_pos", "int", "slow"),
        ("SPOILERS_HANDLE_POSITION", "speedbrake_pct", "pct", "slow"),
        ("APU_SWITCH", "apu_on", "bool", "slow"),
        ("APU_PCT_RPM", "apu_pct", "pct_wide", "slow"),
        ("APU_GENERATOR_SWITCH", "apu_gen_on", "bool", "slow"),
        ("BLEED_AIR_APU", "apu_bleed_on", "bool", "slow"),
        ("BLEED_AIR_ENGINE:1", "bleed_air_on", "bool", "slow"),
        # MSFS 2024's modular pneumatic packs: numeric component indices
        # one and two are the left/right packs on the stock airliners.
        ("PNEUMATICS_PACK_STATUS:1", "pack_left_on", "bool", "slow"),
        ("PNEUMATICS_PACK_STATUS:2", "pack_right_on", "bool", "slow"),
        # The de-ice family's switches: engine inlets, wing boots, the
        # windshield, the props, and the panel/AoA probe.
        ("ENG_ANTI_ICE:1", "engine_anti_ice_on", "bool", "slow"),
        ("STRUCTURAL_DEICE_SWITCH", "wing_deice_on", "bool", "slow"),
        ("WINDSHIELD_DEICE_SWITCH", "window_heat_on", "bool", "slow"),
        ("PROP_DEICE_SWITCH:1", "prop_deice_on", "bool", "slow"),
        ("PANEL_ANTI_ICE_SWITCH", "aoa_heat_on", "bool", "slow"),
        # The engine-driven hydraulic pressure and the electric pump's
        # switch (the var's own units vary by model -- a "pressure
        # normal" check reads it as nonzero, not as a figure).
        ("ENG_HYDRAULIC_PRESSURE:1", "hydraulic_pressure", "raw", "slow"),
        ("HYDRAULIC_SWITCH", "hydraulic_pump_on", "bool", "slow"),
        ("PRESSURIZATION_CABIN_ALTITUDE", "cabin_altitude_ft", "raw", "slow"),
        ("PRESSURIZATION_CABIN_ALTITUDE_GOAL", "cabin_altitude_goal_ft",
         "raw", "slow"),
        ("PRESSURIZATION_PRESSURE_DIFFERENTIAL", "pressurization_diff_psi",
         "raw", "slow"),
        ("DECISION_HEIGHT", "minimums_ft", "raw", "slow"),     # Feet
        # The signs and lamps past the usual six.
        ("CABIN_NO_SMOKING_ALERT_SWITCH", "no_smoking_sign", "bool", "slow"),
        ("LIGHT_LOGO_ON", "logo_light", "bool", "slow"),
        ("LIGHT_WING_ON", "wing_light", "bool", "slow"),
        ("LIGHT_RECOGNITION", "recog_light", "bool", "slow"),
    ) + _PER_ENGINE_REQUESTS

    def __init__(self, poll_interval: float = 0.25, request_timeout_ms: int = 400,
                 dll_path: str = ""):
        self.poll_interval = poll_interval
        self.request_timeout_ms = request_timeout_ms
        # A SimConnect library to prefer over the wrapper's bundled one
        # (sim.simconnect_dll); the 2024 SDK's is found on its own.
        self.dll_path = dll_path
        self._sim = None
        self._requests = None
        self._connected = False
        self._missing: set[str] = set()
        # The study-level add-on the loaded aeroplane belongs to, as
        # models.py names it. Set from the title read; an entry in
        # MSFS_ALIASES then answers stock wire names with the model's
        # own L: variables, in both the batched read and the writes.
        self._model = ""
        # The propeller rotation list is static engines.cfg data, cached
        # per aircraft title because scanning the package folders in the
        # telemetry loop would be absurd.
        self._prop_rotation_title = ""
        self._prop_rotation_dirs: tuple[float, ...] = ()
        # The rest of the package's static envelope, cached with the same
        # title: certified ceiling, reference speeds and rated piston RPM.
        self._aircraft_config_title = ""
        self._aircraft_config = None
        # How often each variable that has never answered has been asked.
        self._silent: dict[str, int] = {}
        self._state = AircraftState()
        self._lock = threading.Lock()
        # Public reads and writes are serialized on this re-entrant lock by
        # serialized_methods; the telemetry lane can therefore poll while
        # control and radio writes arrive from other runtime lanes.
        self._io_lock = threading.RLock()
        # Events are mapped to the simulator once each and kept. Mapping is a
        # round trip, and tuning a radio should not pay for one.
        self._events: dict[bytes, object] = {}
        # When the pushback toggle was last sent: the event is a toggle,
        # so a second press while the first push is still active sends it
        # home rather than hurry it up.
        self._push_sent_at = float("-inf")
        # "guided" for a stock push steered through KEY_TUG_HEADING,
        # "toggle" for the unguided stock push. The mode is ownership
        # bookkeeping, not a claim that GSX or another integration uses the
        # same mechanism.
        self._push_mode = ""
        # The two tiers, split once rather than on every read. _slow_all
        # is the slow tier whole; _slow is it trimmed to the engines the
        # roster reports, rebuilt when the count moves -- an out-of-range
        # index still answers on SimConnect, so asking a twin for fifteen
        # engines is phantom reads paid for on every pass, not missing
        # data.
        self._fast = tuple((n, a, k) for n, a, k, tier in self.REQUESTS
                           if tier == "fast")
        self._slow_all = tuple((n, a, k) for n, a, k, tier in self.REQUESTS
                               if tier != "fast")
        self._slow = self._slow_all
        # How many engines the current _slow was built for; -1 makes the
        # first read rebuild it.
        self._engines_polled = -1
        self._next_slow = 0
        # Whether the next read takes every variable rather than a slice.
        self._full_sweep = True
        # The latest value of every variable, whichever tier it came from, so
        # a read that only refreshed some of them still returns a whole
        # aircraft.
        self._values: dict[str, object] = {}
        self._empty_reads = 0
        # Whether the simulator has ever told us the flight was running. The
        # wrapper's flag starts False and only turns True on a SimStart
        # event, so connecting to a sim that is already flying leaves it
        # False for ever -- which means "not running" is only evidence of
        # anything once it has been True at least once.
        self._seen_running = False
        # The last position seen and how long a teleport is marked for. A
        # slew or a map relocation is a jump no groundspeed could cover;
        # flagging it for a moment keeps the change-watchers from firing
        # on a position the aeroplane did not fly to. X-Plane does the
        # same check in sim/xplane.py.
        self._last_geo: tuple[float, float, float] | None = None
        self._relocated_until = 0.0
        # Which of the two ways of setting a frequency works, per radio and
        # per active/standby. Not one answer for the whole simulator: MSFS
        # 2024 takes COM_RADIO_SET_HZ for the active frequency and does not
        # recognise COM_STBY_RADIO_SET_HZ at all, so a single flag learned
        # from the active radio silently breaks the standby one.
        self._freq_event_style: dict[tuple[int, bool], str] = {}
        # One data definition per written variable, made on first use. A
        # variable the simulator does not have fails its first write and is
        # remembered as unwritable rather than asked for again every tick.
        self._writers: dict[str, object] = {}
        self._unwritable: set[str] = set()
        # send id -> simvar name for writes, so a NAME_UNRECOGNIZED
        # exception that only arrives later can still be tied to the
        # variable that caused it (writes answer S_OK at the call and
        # refuse asynchronously, exactly like the read definitions).
        self._write_send_names: dict[int, str] = {}
        self._event_send_names: dict[int, bytes] = {}
        self._dead_events: set[bytes] = set()
        # Replies to RequestSystemState, keyed by request ID, parked here by
        # the wrapped state handler until somebody asks for them. The reply
        # arrives on the wrapper's dispatch thread, so both sides take this
        # little lock.
        self._system_state: dict[int, str] = {}
        self._system_state_lock = threading.Lock()
        self._flight_plan_modern = False
        self._flight_plan_modern_at = 0.0
        self._flight_plan_legacy_sent = False
        # The one-definition read: every numeric variable in one request's
        # answer rather than a send-and-wait each. See _make_batch.
        self._batch_names: tuple[str, ...] = ()
        self._batch_set: frozenset[str] = frozenset()
        self._batch_raw: dict[str, float] = {}
        self._batch_at = 0.0
        self._batch_def_id = None
        self._batch_req_id = None
        self._batch_hook = None
        self._batch_fails = 0
        self._batch_retry_at = 0.0
        self._batch_backoff_s = 2.0
        self._batch_lock = threading.Lock()
        # Send id -> name for the definition's AddToDataDefinition calls,
        # so an UNRECOGNIZED exception can be tied to the variable that
        # raised it (they arrive on the pump, not as the call's result).
        self._batch_send_names: dict[int, str] = {}
        self._early_batch_refused: set[int] = set()
        # Leaf lock guarding event/writer/refusal maps shared with the
        # SimConnect dispatch thread (never held across DLL calls).
        self._state_lock = threading.Lock()
        self._pending_pushback_refusals: list[bytes] = []
        self._text_refreshed_at: dict[str, float] = {}

    @property
    def connected(self) -> bool:
        return self._connected

    # The call the 2024 library has and the wrapper's bundled 2020 one does
    # not: AI aircraft created in a livery (see integrations.ailiveries).
    LIVERY_CALL = "SimConnect_AICreateNonATCAircraft_EX1"

    def _open(self, SimConnect):
        """The session, on the 2024 SDK's library where there is one.

        The wrapper loads its own bundled SimConnect.dll, which is 2020's:
        it talks to 2024 well enough, but it has no call to create an AI
        aircraft in a livery, so every detailed aeroplane was drawn in the
        model's house colours. The wrapper takes another library by path
        and works unchanged on it (measured: position, radios, title read
        the same). Anything that goes wrong with that library falls back
        to the bundled one, which is what this always used.
        """
        library = None
        try:
            from ..integrations.facilities import find_simconnect

            found = find_simconnect(self.dll_path)
            if found is not None and hasattr(ctypes.WinDLL(str(found)),
                                             self.LIVERY_CALL):
                library = str(found)
        except Exception:
            library = None
        if library is not None:
            try:
                session = SimConnect(library_path=library)
                log.info("simulator session on %s", library)
                return session
            except Exception:
                log.info("the SimConnect library at %s would not connect; "
                         "using the bundled one", library, exc_info=True)
        return SimConnect()

    def _quick_replies(self) -> None:
        """Wait on each reply at the dispatch thread's cadence, not the
        wrapper's. Its ``get_data`` sleeps ten milliseconds between checks,
        so a variable the simulator answered in two still costs the nap --
        with every variable read one at a time that put a tick's read over
        half a second. The timeout keeps its own meaning exactly (the
        request's ``attemps`` count of those naps); only the poll is finer.
        """
        sim = self._sim
        if sim is None:
            return
        request_data = sim.request_data

        def get_data(request) -> bool:
            request_data(request)
            began = time.monotonic()
            deadline = began + getattr(request, "attemps", 10) * 0.01
            while request.outData is None and time.monotonic() < deadline:
                # Poll fast for immediate replies, back off slightly on slow/missing ones.
                time.sleep(0.001 if (time.monotonic() - began) < 0.010 else 0.005)
            return request.outData is not None

        sim.get_data = get_data

    # ------------------------------------------------------------------
    # one ask for everything
    # ------------------------------------------------------------------
    #
    # The wrapper reads each variable as its own request: a send, then a
    # wait for the reply to land on the dispatch thread -- a round trip
    # over the SimConnect pipe of a few milliseconds, more than a hundred
    # times a read, which is what put "tick.read took 5xx ms" through the
    # log every quarter second. The same data comes back in a single
    # message when the variables sit in one definition: asked once, the
    # reply carries every value packed in definition order. What follows
    # builds that definition from the same tables the wrapper reads, asks
    # once a read, and hands the pieces out by name; a variable that will
    # not join it keeps the per-request path, as do the strings, whose
    # widths a packed reply cannot be walked for.

    # Consecutive batch requests that go unanswered before the batch is
    # given up on for the session and every variable is read on its own
    # again. One silence is a hiccup the old path had the same answer for.
    BATCH_FAILURES = 3

    def _definition_for(self, name: str):
        """The ``(variable, unit)`` bytes one request name stands for.

        The same lookup ``AircraftRequests.find`` makes, without the
        request it would build: an ``:N`` index becomes the ``:index``
        key, and is put back on the variable rather than left to
        ``Request.setIndex`` -- the batch has no Request to set one on.
        """
        key, index = name, None
        if ":" in name:
            base, _, index = name.partition(":")
            key = f"{base}:index"
        for helper in getattr(self._requests, "list", ()):
            entry = getattr(helper, "list", {}).get(key)
            if entry is None:
                continue
            var, unit = entry[1], entry[2]
            if index is not None:
                var = var.replace(b":index", (":" + index).encode())
            # A study-level add-on bypasses the stock variable: ask the
            # L: variable it publishes instead, as a plain number.
            alias = MSFS_ALIASES.get(self._model, {}).get(var.decode())
            if alias is not None:
                var, unit = alias.encode(), b"Number"
            return var, unit
        return None

    def _make_batch(self) -> None:
        """Build the one definition a read asks for, and the reply hook.

        Every numeric variable in :data:`REQUESTS` that the simulator
        accepts joins the definition, in REQUESTS order; the reply packs
        its datums in that order, so the name list kept beside it is the
        unpacking key. A variable the definition refuses is left to the
        per-request path, where it fails its own way as before.
        """
        sim, requests = self._sim, self._requests
        if sim is None or requests is None:
            return
        try:
            from ..integrations.aitraffic import install_dispatch, remove_dispatch

            if self._batch_hook is not None:
                remove_dispatch(sim, self._batch_hook)
                self._batch_hook = None
            def_id = sim.new_def_id()
            req_id = sim.new_request_id()
        except Exception:
            log.debug("no free ids for the batched read", exc_info=True)
            return
        names: list[str] = []
        float64 = _datatype_id("FLOAT64", 4)
        lock = getattr(self, "_batch_lock", None)
        with lock if lock is not None else contextlib.nullcontext():
            self._batch_names = ()
            self._batch_set = frozenset()
            self._batch_send_names = {}
            self._early_batch_refused = set()
        # The hook goes on before the asks: a refused variable is refused on
        # the pump, possibly while the loop is still adding the rest.
        # Publish each send_id and name immediately under _batch_lock so an
        # async exception arriving on the pump thread never misses the lookup.
        self._batch_hook = install_dispatch(sim, self._batch_heard)
        for name, _attribute, kind, _tier in self.REQUESTS:
            if kind == "text":
                continue
            found = self._definition_for(name)
            if found is None:
                continue
            var, unit = found
            try:
                err = sim.dll.AddToDataDefinition(
                    sim.hSimConnect, def_id.value, var, unit, float64,
                    0, _unused())
            except Exception:
                err = 1
            if sim.IsHR(err, 0):
                sid = 0
                try:
                    send_id = ctypes.c_uint32(0)
                    sim.dll.GetLastSentPacketID(
                        sim.hSimConnect, ctypes.byref(send_id))
                    sid = int(send_id.value)
                except Exception:
                    # No send id, no refused-name bookkeeping: the batch
                    # still answers, the old strict count decides.
                    pass
                with lock if lock is not None else contextlib.nullcontext():
                    if sid and sid in self._early_batch_refused:
                        self._early_batch_refused.discard(sid)
                        self._missing.add(name)
                        log.info("simvar %s refused in the batched "
                                 "definition; reading without it", name)
                    else:
                        if sid:
                            self._batch_send_names[sid] = name
                        names.append(name)
                        self._batch_names = tuple(names)
                        self._batch_set = frozenset(names)
            else:
                # The simulator refused the name outright: it is missing
                # for this session, which is exactly what _missing means.
                with lock if lock is not None else contextlib.nullcontext():
                    self._missing.add(name)
                log.debug("simvar %s refused at definition", name)
        with lock if lock is not None else contextlib.nullcontext():
            missing = getattr(self, "_missing", ())
            self._batch_names = tuple(n for n in self._batch_names if n not in missing)
            self._batch_set = frozenset(self._batch_names)
            if not self._batch_names:
                return
            self._batch_def_id = def_id
            self._batch_req_id = req_id

    def _batch_heard(self, data) -> bool:
        """Take the batch's reply off the pump and file every value.

        A variable the simulator does not have is not refused at
        AddToDataDefinition -- that answers 0 and the refusal arrives as an
        exception on the pump, and the definition quietly ships without the
        datum. Its replies then carry one fewer value than names, which a
        strict count reads as corruption every pass: three of those and the
        batch is dropped for the session, back to a send-and-wait per
        variable. The exception's send id ties it to the call that raised
        it, so the name it cost is taken out of the unpacking key -- and
        out of the per-variable rotation too, since there is nothing to
        hear there either.
        """
        try:
            if not data:
                return False
            msg_size = int(data.contents.dwSize)
            if msg_size < 12:
                return False
            msg_id = data.contents.dwID
            if msg_id == _exception_id():
                if msg_size < ctypes.sizeof(_ExcHeader):
                    return False
                exc = ctypes.cast(
                    data, ctypes.POINTER(_ExcHeader)).contents
                # UNKNOWN_SENDID is the send id of the call that failed;
                # dwSendID is the simulator's own and the same for all.
                sid = int(exc.UNKNOWN_SENDID)
                lock = getattr(self, "_batch_lock", None)
                state_lock = getattr(self, "_state_lock", None)
                with lock if lock is not None else contextlib.nullcontext():
                    refused = self._batch_send_names.pop(sid, None)
                    if refused is not None:
                        self._missing.add(refused)
                        self._batch_names = tuple(
                            n for n in self._batch_names if n != refused)
                        self._batch_set = frozenset(self._batch_names)
                if refused is not None:
                    log.info("simvar %s refused in the batched "
                             "definition; reading without it", refused)
                    return False
                with state_lock if state_lock is not None else contextlib.nullcontext():
                    refused = self._write_send_names.pop(sid, None)
                    if refused is not None:
                        self._unwritable.add(refused)
                        for k in list(self._writers):
                            if k == refused or (isinstance(k, tuple) and k[0] == refused):
                                self._writers.pop(k, None)
                if refused is not None:
                    log.info("simvar %s refused on write; "
                             "marked unwritable", refused)
                    return False
                with state_lock if state_lock is not None else contextlib.nullcontext():
                    refused = self._event_send_names.pop(sid, None)
                    if refused is not None:
                        self._dead_events.add(refused)
                        self._events.pop(refused, None)
                        if (refused in MsfsPushback.TOGGLE_EVENTS
                                or refused in MsfsPushback.HEADING_EVENTS):
                            pending = getattr(self, "_pending_pushback_refusals", None)
                            if pending is None:
                                pending = self._pending_pushback_refusals = []
                            pending.append(refused)
                if refused is not None:
                    log.info("sim event %s refused; "
                             "marked uncallable", refused)
                elif int(exc.dwException) == 3:
                    # Buffer early NAME_UNRECOGNIZED arriving before
                    # _make_batch records GetLastSentPacketID.
                    early = getattr(self, "_early_batch_refused", None)
                    if early is not None and sid:
                        with lock if lock is not None else contextlib.nullcontext():
                            early.add(sid)
                    log.debug("SimConnect NAME_UNRECOGNIZED (send_id=%s)", sid)
                return False
            if msg_id not in _objectdata_ids():
                return False
            header_size = ctypes.sizeof(_BatchHeader)
            if msg_size < header_size:
                return False
            reply = ctypes.cast(
                data, ctypes.POINTER(_BatchHeader)).contents
            lock = getattr(self, "_batch_lock", None)
            with lock if lock is not None else contextlib.nullcontext():
                req_id = self._batch_req_id
                names = self._batch_names
            if req_id is None or reply.dwRequestID != req_id.value:
                return False
            count = len(names)
            needed = header_size + count * ctypes.sizeof(ctypes.c_double)
            if reply.dwDefineCount != count or msg_size < needed:
                log.debug("batched reply holds %d datums (size=%d), "
                          "expected %d (need=%d)",
                          reply.dwDefineCount, msg_size, count, needed)
                with lock if lock is not None else contextlib.nullcontext():
                    self._batch_at = 0.0
                return True
            base = ctypes.addressof(data.contents) + header_size
            values = (ctypes.c_double * count).from_address(base)
            with lock if lock is not None else contextlib.nullcontext():
                if self._batch_req_id is not req_id:
                    return False
                self._batch_raw = dict(zip(names, values, strict=True))
                self._batch_at = time.monotonic()
        except Exception:
            log.debug("could not read a batched reply", exc_info=True)
            return False
        return True

    def _batch_read(self) -> bool:
        """One ask for the whole definition. True when the lot came back.

        Never waits for it. The reply is the simulator's to send on its
        own frame clock -- the live MSFS read measured half a second and
        more in this wait, which is a control loop that thinks twice a
        second flying a twelve-hundred-horsepower aeroplane. The ask is
        pipelined instead: fired, answered whenever the frame pump
        delivers it, re-fired the read after that -- the aeroplane is
        flown on telemetry a frame or two old, which is what every
        autopilot in the sky does, rather than on telemetry that is
        fresh twice a second. A reply that never comes at all still
        counts against the batch exactly as before.
        """
        sim = self._sim
        if sim is None:
            return False
        lock = getattr(self, "_batch_lock", None)
        with lock if lock is not None else contextlib.nullcontext():
            if not self._batch_names:
                return False
            batch_at = float(getattr(self, "_batch_at", 0.0) or 0.0)
            req_id = self._batch_req_id
            def_id = self._batch_def_id
        if req_id is None or def_id is None:
            return False
        now = time.monotonic()
        fresh = batch_at > float(
            getattr(self, "_batch_consumed_at", 0.0) or 0.0)
        if fresh:
            self._batch_consumed_at = batch_at
            self._batch_fails = 0
            self._batch_backoff_s = 2.0
            self._batch_retry_at = 0.0
        asked_at = float(getattr(self, "_batch_asked_at", 0.0) or 0.0)
        # No ask outstanding -- or one the simulator has had far longer
        # than a frame to answer, which is the ask that was never heard
        # -- sends the next one. An expiry with nothing answered is the
        # batch's failure count; a control loop that simply outruns the
        # frame clock is not one.
        budget = min(self.request_timeout_ms / 1000.0, 0.4)
        expired = asked_at > 0.0 and not fresh and now - asked_at > budget
        if expired:
            self._batch_fails += 1
        if asked_at == 0.0 or fresh or expired:
            try:
                err = sim.dll.RequestDataOnSimObjectType(
                    sim.hSimConnect, req_id.value,
                    def_id.value, 0, _user_type())
                if sim.IsHR(err, 0):
                    self._batch_asked_at = now
                else:
                    return False
            except Exception:
                return False
        return fresh

    def connect(self) -> bool:
        try:
            from SimConnect import AircraftRequests, SimConnect
        except ImportError:
            log.warning("SimConnect package not installed; sim link unavailable")
            return False
        try:
            self._sim = self._open(SimConnect)
            # One call at a time on this session, whichever thread makes it
            # (see meridianatc.sim.serial).
            serialize(self._sim.dll)
            self._quick_replies()
            self._requests = AircraftRequests(self._sim, _time=self.request_timeout_ms)
            # Clear stale session caches BEFORE _make_batch() so synchronous
            # refusals recorded during batch definition are preserved.
            batch_lock = getattr(self, "_batch_lock", None)
            with batch_lock if batch_lock is not None else contextlib.nullcontext():
                self._batch_raw = {}
                self._batch_at = 0.0
                self._batch_fails = 0
                self._batch_asked_at = 0.0
                self._batch_consumed_at = 0.0
                self._batch_retry_at = 0.0
                self._batch_backoff_s = 2.0
                self._batch_send_names.clear()
                self._early_batch_refused.clear()
                self._batch_def_id = None
                self._batch_req_id = None
                self._missing.clear()
            state_lock = getattr(self, "_state_lock", None)
            with state_lock if state_lock is not None else contextlib.nullcontext():
                self._events.clear()
                self._dead_events.clear()
                self._event_send_names.clear()
                self._write_send_names.clear()
                self._writers.clear()
                self._unwritable.clear()
                pending = getattr(self, "_pending_pushback_refusals", None)
                if pending is not None:
                    pending.clear()
            self._freq_event_style.clear()
            self._silent.clear()
            self._values.clear()
            self._text_refreshed_at.clear()
            self.define_our_variables(self._requests)
            self._make_batch()
            self._capture_system_state(self._sim)
            self._connected = True
            self._empty_reads = 0
            self._next_slow = 0
            self._engines_polled = -1
            self._full_sweep = True
            self._seen_running = False
            self._push_sent_at = float("-inf")
            self._push_mode = ""
            self.__dict__.pop("_pushback_ctl", None)
            log.info("connected to the simulator")
            return True
        except Exception as exc:
            log.info("simulator not available: %s", exc)
            self._sim = None
            self._requests = None
            self._connected = False
            self._batch_names = ()
            self._batch_set = frozenset()
            self._batch_raw = {}
            return False

    # The variables the wrapper's request table does not have, in its own
    # format: description, SimConnect name, the unit asked for, settable.
    # The speeds are asked for in knots, which SimConnect converts to
    # whatever the variable's own unit is. UNVERIFIED on a running 2024:
    # the names are the SDK's simulation variables reference.
    OUR_VARIABLES: dict[str, list] = {
        "TRANSPONDER_STATE:index": [
            "Transponder mode: 0 off, 1 standby, 2 test, 3 on, 4 alt",
            b"TRANSPONDER STATE:index", b"Enum", "N"],
        # The wrapper either lacks these outright or keeps only the
        # unindexed key, which _definition_for cannot use for an engine or
        # avionics index. They are ordinary published SimVars; without the
        # entries their checklist fields stay None forever on MSFS.
        "AUTOPILOT_ALTITUDE_LOCK_VAR:index": [
            "The altitude the autopilot holds or captures",
            b"AUTOPILOT ALTITUDE LOCK VAR:index", b"Feet", "N"],
        "DESIGN_CRUISE_ALT": [
            "The flight model's cruise altitude",
            b"DESIGN CRUISE ALT", b"Feet", "N"],
        "GENERAL_ENG_STARTER_ACTIVE:index": [
            "Whether one engine starter is engaged",
            b"GENERAL ENG STARTER ACTIVE:index", b"Bool", "N"],
        "TURB_ENG_IGNITION_SWITCH:index": [
            "Whether one turbine ignition switch is on",
            b"TURB ENG IGNITION SWITCH:index", b"Bool", "N"],
        "TURB_ENG_CONDITION_LEVER_POSITION:index": [
            "One turbine condition lever's detent",
            b"TURB ENG CONDITION LEVER POSITION:index", b"Enum", "N"],
        "APU_SWITCH": [
            "Whether the APU switch is on", b"APU SWITCH", b"Bool", "N"],
        "BLEED_AIR_APU": [
            "Whether APU bleed air is on", b"BLEED AIR APU", b"Bool", "N"],
        "BLEED_AIR_ENGINE:index": [
            "Whether one engine bleed is on",
            b"BLEED AIR ENGINE:index", b"Bool", "N"],
        "PNEUMATICS_PACK_STATUS:index": [
            "Whether one pneumatic pack is enabled",
            b"PNEUMATICS PACK STATUS:index", b"Bool", "N"],
        "ENG_TILT_PITCH_PERCENT_EX1:index": [
            "One engine's tilt travel, 0 minimum to 1 maximum",
            b"ENG TILT PITCH PERCENT EX1:index", b"Percent Over 100", "N"],
        "WINDSHIELD_DEICE_SWITCH": [
            "Whether windshield heat is on",
            b"WINDSHIELD DEICE SWITCH", b"Bool", "N"],
        "AMBIENT_PRECIP_RATE": [
            "Precipitation rate, millimetres of water an hour",
            b"AMBIENT PRECIP RATE", b"millimeters of water", "N"],
        "DESIGN_TAKEOFF_SPEED": [
            "The model's design takeoff speed",
            b"DESIGN TAKEOFF SPEED", b"Knots", "N"],
        "DESIGN_SPEED_MIN_ROTATION": [
            "The model's minimum rotation speed",
            b"DESIGN SPEED MIN ROTATION", b"Knots", "N"],
        # The MSFS 2024 helicopter variables (SDK "Helicopter
        # Variables") the wrapper's own HelicopterSpecificData does not
        # have. Percent-over-100 natively, asked for as Percent and
        # renormalised in _convert all the same. UNVERIFIED on a
        # running 2024.
        "NUM_OF_MAIN_ROTORS": [
            "How many main rotors the helicopter has",
            b"NUMBER OF MAIN ROTORS", b"Number", "N"],
        "TAIL_ROTOR_PEDAL_POSITION": [
            "The tail rotor pedals, per cent",
            b"TAIL ROTOR PEDAL POSITION", b"Percent", "N"],
        "ROTOR_BRAKE_AVAILABLE": [
            "Whether the model has a rotor brake",
            b"ROTOR BRAKE AVAILABLE", b"Bool", "N"],
        "ROTOR_GOV_TARGET_PCT:index": [
            "The governor's target RPM, per cent of nominal",
            b"ROTOR GOV TARGET PCT:index", b"Percent", "N"],
        "ROTOR_GOV_ACTIVE:index": [
            "Whether the rotor governor is active",
            b"ROTOR GOV ACTIVE:index", b"Bool", "N"],
        # Fuel beyond the legacy [FUEL]-section names: what of the
        # capacity can never be burned, whether the model is a 2024
        # [FUEL_SYSTEM] one, and the fuel-system tank variables the
        # turnaround refuels through on those. The tank index is a
        # position in the model's fuel system, not a named legacy tank.
        # UNVERIFIED on a running 2024: whether QUANTITY is writable per
        # tank is up to the model.
        "UNUSABLE_FUEL_QUANTITY": [
            "The fuel that can never be drawn",
            b"UNUSABLE FUEL TOTAL QUANTITY", b"Gallons", "N"],
        "NEW_FUEL_SYSTEM": [
            "Whether the model uses the [FUEL_SYSTEM] section",
            b"NEW FUEL SYSTEM", b"Bool", "N"],
        "FUELSYSTEM_TANK_QUANTITY:index": [
            "Fuel in one fuel-system tank",
            b"FUELSYSTEM TANK QUANTITY:index", b"Gallons", "Y"],
        "FUELSYSTEM_TANK_CAPACITY:index": [
            "Capacity of one fuel-system tank",
            b"FUELSYSTEM TANK CAPACITY:index", b"Gallons", "N"],
        "FUELSYSTEM_TANK_COUNT": [
            "How many fuel-system tanks the model has",
            b"FUELSYSTEM TANK COUNT", b"Number", "N"],
        # The pushback service on the user's own stand (SDK Services
        # Variables): whether the parking space offers a tug, whether one
        # has been asked for and is still coming, and whether it is
        # attached. UNVERIFIED on a running 2024.
        "PUSHBACK_AVAILABLE": [
            "Whether a push back is available on the parking space",
            b"PUSHBACK AVAILABLE", b"Bool", "N"],
        "PUSHBACK_WAIT": [
            "Whether a pushback has been asked for and is still coming",
            b"PUSHBACK WAIT", b"Bool", "N"],
        "PUSHBACK_ATTACHED": [
            "Whether the pushback tug is attached to the aircraft",
            b"PUSHBACK ATTACHED", b"Bool", "N"],
        # The simulator's own clock, seconds since Zulu/local midnight --
        # environment variables the wrapper's table does not carry, asked
        # for in their native seconds so no conversion is owed.
        "ZULU TIME": [
            "Seconds since midnight Zulu",
            b"ZULU TIME", b"Seconds", "N"],
        "LOCAL TIME": [
            "Seconds since midnight local",
            b"LOCAL TIME", b"Seconds", "N"],
        # Independent control positions and surface deflections for the
        # physical free-and-correct checklist execution. The left/right
        # aileron variables are the SDK's documented replacement for the
        # input-only AILERON POSITION on aircraft whose own controls are
        # driven by a computer or another pilot model.
        "AILERON_LEFT_DEFLECTION": [
            "Left aileron surface deflection",
            b"AILERON LEFT DEFLECTION", b"Radians", "N"],
        "AILERON_RIGHT_DEFLECTION": [
            "Right aileron surface deflection",
            b"AILERON RIGHT DEFLECTION", b"Radians", "N"],
        "ELEVATOR_DEFLECTION": [
            "Elevator surface deflection",
            b"ELEVATOR DEFLECTION", b"Radians", "N"],
        "RUDDER_DEFLECTION": [
            "Rudder surface deflection",
            b"RUDDER DEFLECTION", b"Radians", "N"],
        "YOKE_X_POSITION": [
            "Cockpit roll-control position",
            b"YOKE X POSITION", b"Position", "N"],
        "YOKE_Y_POSITION": [
            "Cockpit pitch-control position",
            b"YOKE Y POSITION", b"Position", "N"],
        "RUDDER_PEDAL_POSITION": [
            "Cockpit rudder-pedal position",
            b"RUDDER PEDAL POSITION", b"Position", "N"],
    }

    # Entries in the wrapper's own tables whose unit the simulator has
    # never heard of: AddToDataDefinition refuses them, so the variable
    # reads as never answering. Fixed here rather than in the wheel.
    BROKEN_UNITS: dict[str, dict[str, list]] = {
        # The variable is torque in percent ("Percent over 100" natively;
        # _convert's pct rule renormalises a 0-16384 answer either way).
        # The wheel's string is a description, not a unit.
        "HelicopterSpecificData": {
            "ENG_TORQUE_PERCENT:index": [
                "Torque, per cent", b"ENG TORQUE PERCENT:index",
                b"Percent", "N"],
        },
        # The wheel's oil-pressure and pressurization units are native
        # psf or worse; the state fields are psi, the unit the checklists
        # and X-Plane both use.
        "EngineData": {
            "GENERAL_ENG_OIL_PRESSURE:index": [
                "Engine oil pressure", b"GENERAL ENG OIL PRESSURE:index",
                b"Psi", "N"],
            "ENG_HYDRAULIC_PRESSURE:index": [
                "Engine hydraulic pressure", b"ENG HYDRAULIC PRESSURE:index",
                b"Psi", "N"],
        },
        "MiscellaneousData": {
            "PRESSURIZATION_PRESSURE_DIFFERENTIAL": [
                "Cabin pressure differential",
                b"PRESSURIZATION PRESSURE DIFFERENTIAL", b"Psi", "N"],
        },
        "ControlsData": {
            "BRAKE_LEFT_POSITION": [
                "Left brake position", b"BRAKE LEFT POSITION", b"Percent", "Y"],
            "BRAKE_RIGHT_POSITION": [
                "Right brake position", b"BRAKE RIGHT POSITION", b"Percent", "Y"],
        },
    }

    @classmethod
    def define_our_variables(cls, requests) -> None:
        """Add :data:`OUR_VARIABLES` to one session's request table.

        On that session's helper object, not on the wrapper's class, so
        nothing outside this program sees the table change.
        """
        for helper_name, fixes in cls.BROKEN_UNITS.items():
            helper = getattr(requests, helper_name, None)
            if helper is not None:
                helper.list = {**type(helper).list, **fixes}
        helper = getattr(requests, "MiscellaneousData", None)
        if helper is None:
            return
        helper.list = {**helper.list, **cls.OUR_VARIABLES}

    def read_now(self, attribute: str):
        """One variable, read now rather than when the rotation reaches it.

        For the first officer, who is about to say the aeroplane disagrees
        with the pilot and must not say it off a value three seconds old.
        None when the simulator has no answer, which is never an objection.
        """
        if not self._connected:
            return None
        for name, attr, kind, _tier in self.REQUESTS:
            if attr == attribute:
                if self._fetch(name, attr, kind):
                    return self._values[attr]
                return None
        return None

    def value(self, attribute):
        """One subscribed variable's last answer, without asking again --
        the batched read's own figure. For the mode probes the first
        officer makes every pass, which want the freshest answer the
        rotation already carries and no fetch of their own.
        """
        return self._values.get(attribute)

    # ------------------------------------------------------------------

    def _get(self, name: str):
        if self._requests is None:
            return None
        batch_lock = getattr(self, "_batch_lock", None)
        with batch_lock if batch_lock is not None else contextlib.nullcontext():
            if name in self._missing:
                return None
            in_batch = name in self._batch_set
            raw = getattr(self, "_batch_raw", {}) or {}
            cached = raw.get(name) if in_batch else None
            has_cached = in_batch and name in raw
        if in_batch:
            if has_cached or time.monotonic() >= getattr(self, "_batch_retry_at", 0.0):
                # The batched read's last answer. During a stalled batch's
                # backoff the last good value is still non-blocking and far
                # better than one timeout per variable on the telemetry lane.
                return cached
            # No cached batch value yet while the batch is backing off: fall
            # back to individual requests only within a small per-read budget.
            if not self._take_fallback_budget():
                return None
        try:
            return self._requests.get(name)
        except Exception as exc:
            # A variable that is not present in this sim version should be
            # asked for once, not every quarter second for the whole flight.
            self._missing.add(name)
            log.debug("simvar %s unavailable: %s", name, exc)
            return None

    # How much per-variable blocking fallback a single read may spend while
    # the batched definition is stalled. The wrapper waits up to its full
    # request timeout per variable; letting every fast and slow name fall
    # back in one pass used to stall telemetry for seconds.
    BATCH_FALLBACK_PER_READ = 2
    BATCH_FALLBACK_MAX_S = 0.25

    def _take_fallback_budget(self) -> bool:
        limit = getattr(self, "_fallback_limit", None)
        if limit is None:
            return True
        if getattr(self, "_fallback_calls", 0) >= limit:
            return False
        if time.monotonic() > getattr(self, "_fallback_deadline",
                                       float("inf")):
            return False
        self._fallback_calls = getattr(self, "_fallback_calls", 0) + 1
        return True

    def _get_live(self, name: str):
        """One variable asked for now, skipping the batched read's cache.

        ``_get`` answers a batched name out of ``_batch_raw``, which only
        a ``read()`` refreshes. A write's confirm loop cannot use it: on
        the thread that also runs the reads the cache cannot move while
        the loop waits, so the just-sent event could never be seen and
        the fallback encoding would fire on top of the one that worked.
        """
        if self._requests is None or name in self._missing:
            return None
        try:
            return self._requests.get(name)
        except Exception as exc:
            self._missing.add(name)
            log.debug("simvar %s unavailable: %s", name, exc)
            return None

    # How many per-request (non-batched) slow variables are refreshed per
    # read. Numeric slow variables come from the batch reply and are applied
    # whole every read; this rotation is only for the few strings and refused
    # names that have no batched datum.
    SLOW_PER_READ = 4

    def read(self) -> AircraftState:
        if not self._connected:
            return AircraftState(connected=False, source="simconnect")

        self._drain_pushback_refusals()
        now_batch = time.monotonic()
        self._fallback_limit = self.BATCH_FALLBACK_PER_READ
        self._fallback_deadline = now_batch + self.BATCH_FALLBACK_MAX_S
        self._fallback_calls = 0
        if self._batch_names and now_batch >= self._batch_retry_at:
            self._batch_read()
            if self._batch_fails >= self.BATCH_FAILURES:
                log.info("batched read stalled; falling back temporarily for %.0f s",
                         self._batch_backoff_s)
                self._batch_retry_at = now_batch + self._batch_backoff_s
                self._batch_backoff_s = min(30.0, self._batch_backoff_s * 2.0)
                self._batch_fails = 0
                # Keep the last good _batch_raw: dropping it is what made the
                # whole fast tier pay a blocking timeout per variable.
        fresh = 0
        for name, attribute, kind in self._fast:
            if self._fetch(name, attribute, kind):
                fresh += 1

        # Trim the slow tier to the roster once the count is in. An
        # unanswered count keeps the old table's reach -- two through
        # four -- which is the reach it had when the table was written.
        engines = int(self._values.get("engine_count") or 0) or 4
        engines = max(1, min(16, engines))
        if engines != self._engines_polled:
            self._slow = tuple(
                (n, a, k) for n, a, k in self._slow_all
                if (m := _ENGINE_ATTR.match(a)) is None
                or int(m.group(1) or m.group(2)) <= engines)
            self._engines_polled = engines
            self._next_slow %= max(1, len(self._slow))

        # And everything else. The first read after connecting takes the lot,
        # because the flight is built from it: the callsign, the aircraft
        # type and the transponder are all in the slow tier, and a session
        # started from a state that has not got round to them yet is a
        # session with no aeroplane in it. After that they rotate.
        # While the simulator is stalled, every fetch below waits out its
        # whole timeout for nothing -- a pass that answers none of them is
        # as informative as the timeouts are slow. It stops being asked.
        if self._empty_reads < self.EMPTY_READS_BEFORE_STALL:
            if self._full_sweep:
                for name, attribute, kind in self._slow:
                    self._fetch(name, attribute, kind)
                self._full_sweep = False
            else:
                # Every numeric slow variable rides the batched reply already
                # in hand; apply the whole slow table from it each read with
                # no extra I/O so switches/lights/fuel/weather are never
                # 10-15 s stale. Only strings and refused names fall back to
                # the per-request rotation.
                for name, attribute, kind in self._slow:
                    if name in self._batch_set:
                        self._fetch(name, attribute, kind)
                manual = [row for row in self._slow
                          if row[0] not in self._batch_set]
                if manual:
                    now_slow = time.monotonic()
                    if self._next_slow >= len(manual):
                        self._next_slow = 0
                    for _ in range(min(self.SLOW_PER_READ, len(manual))):
                        (name, attribute,
                         kind) = manual[self._next_slow]
                        self._next_slow = (self._next_slow + 1) % len(manual)
                        if kind == "text" and attribute in self._values:
                            last = self._text_refreshed_at.get(name, 0.0)
                            if now_slow - last < 10.0:
                                continue
                            self._text_refreshed_at[name] = now_slow
                        elif kind == "text":
                            self._text_refreshed_at[name] = now_slow
                        self._fetch(name, attribute, kind)
        self._fallback_limit = None

        if not fresh and not self._values:
            # The connection object exists but the sim has gone away.
            self._connected = False
            return AircraftState(connected=False, source="simconnect")
        if not fresh:
            # Nothing that moves came back. One empty pass is a hiccup; a
            # run of them is a stalled simulator, and a longer run is a
            # gone one.
            self._empty_reads += 1
            if self._empty_reads >= self.EMPTY_READS_BEFORE_GONE:
                self._connected = False
                return AircraftState(connected=False, source="simconnect")
        else:
            self._empty_reads = 0

        state = AircraftState(connected=True, source="simconnect")
        state.stalled = self._empty_reads >= self.EMPTY_READS_BEFORE_STALL
        # ``connected`` on the state means fresh, as it does on the
        # X-Plane source; the link stays ``_connected`` until gone.
        state.connected = not state.stalled
        for attribute, value in self._values.items():
            setattr(state, attribute, value)
        if (state.title and state.engine_count > 0
                and state.engine_type in (0, 5)):
            if state.title != self._prop_rotation_title:
                from .msfsconfig import propeller_rotation
                try:
                    self._prop_rotation_dirs = propeller_rotation(
                        state.title, int(state.engine_count))
                except Exception:
                    log.info("could not read propeller rotation for %s",
                             state.title, exc_info=True)
                    self._prop_rotation_dirs = ()
                self._prop_rotation_title = state.title
            state.prop_rotation_dirs = self._prop_rotation_dirs
        if state.title and state.title != self._aircraft_config_title:
            from .msfsconfig import aircraft_config
            try:
                self._aircraft_config = aircraft_config(state.title)
            except Exception:
                log.info("could not read aircraft configuration for %s",
                         state.title, exc_info=True)
                self._aircraft_config = None
            self._aircraft_config_title = state.title
        cfg = self._aircraft_config
        if cfg is not None:
            if cfg.certified_ceiling_ft > 0.0:
                state.service_ceiling_ft = cfg.certified_ceiling_ft
            if cfg.cruise_alt_ft > 0.0:
                state.design_cruise_alt_ft = cfg.cruise_alt_ft
            if cfg.max_indicated_kt > 0.0:
                state.max_indicated_kt = cfg.max_indicated_kt
            if cfg.flap_max_kt > 0.0:
                state.flap_max_kt = cfg.flap_max_kt
            if cfg.gear_max_kt > 0.0:
                state.gear_max_kt = cfg.gear_max_kt
            if cfg.max_mach > 0.0 and not state.mach_max_operate:
                state.mach_max_operate = cfg.max_mach
            if cfg.max_rated_rpm > 0.0:
                state.max_rated_rpm = cfg.max_rated_rpm
        model = msfs_model_key(state.title)
        if model != self._model:
            # A new aeroplane, or the title just answered. Rebuild the
            # batch with the add-on's variable names in place of the
            # stock ones it bypasses, and re-ask what never answered.
            self._model = model
            self._reset_model_caches()
        state.indicated_airspeed_kt = max(0.0, state.indicated_airspeed_kt)
        state.true_airspeed_kt = max(0.0, state.true_airspeed_kt)
        state.ground_speed_kt = max(0.0, state.ground_speed_kt)
        if state.engine_type == 6:
            state.is_electric = True
        state.paused = self._is_paused()
        # A menu move or a slew is a position the aeroplane could not have
        # flown to -- further than its groundspeed could carry it since
        # the last read. Marked for a couple of seconds so the change-
        # watchers hold rather than fire on the delta.
        now = time.monotonic()
        if state.has_position:
            if self._last_geo is not None:
                lat0, lon0, t0 = self._last_geo
                dt = max(0.05, now - t0)
                dlat = (state.latitude - lat0) * 60.0
                delta_lon = (state.longitude - lon0 + 180.0) % 360.0 - 180.0
                dlon = (delta_lon
                        * math.cos(math.radians((state.latitude + lat0) / 2))
                        * 60.0)
                reach_nm = (state.ground_speed_kt or 0.0) / 3600.0 * dt * 2.5 + 0.25
                if math.hypot(dlat, dlon) > reach_nm:
                    self._relocated_until = now + 2.0
            self._last_geo = (state.latitude, state.longitude, now)
        state.relocated = now < self._relocated_until
        state.unavailable = self._unavailable_fields(state)
        self._derive(state)
        # A turboprop whose own condition-lever variable never answered
        # carries that lever on the mixture axis -- the engines.cfg
        # without DisableMixtureControls is why the red knob is the same
        # three stops there. Per engine, the way the levers sit: a twin
        # can publish the enum on one axis and not the other.
        if state.engine_type == 5 and "condition_pct" not in self._values:
            state.condition_pct = state.mixture_pct
        if state.engine_type == 5:
            for i in range(2, 17):
                if f"eng{i}_condition_pct" not in self._values:
                    setattr(state, f"eng{i}_condition_pct",
                            getattr(state, f"eng{i}_mixture_pct"))
        # The tug steering loop belongs to the source rather than to the
        # autonomous phase: a push the user asked for over the radio needs
        # the same correction as one the FO started, and the telemetry lane
        # is the only place with a fresh heading often enough. The state
        # machine itself rate-limits the SimConnect events and requires
        # positive activity so a correction cannot resurrect a cancelled
        # push. Paused telemetry is frozen; steering at it only queues
        # events for unpause.
        pushback = self.__dict__.get("_pushback_ctl")
        if pushback is not None and state.connected and not state.paused:
            pushback.guide(state.heading_true,
                           active=self._pushback_activity(state))
            self._sync_pushback_controller(pushback)
        with self._lock:
            self._state = state
        return state

    # How many reads in a row may come back with nothing moving before the
    # simulator is taken to be stalled -- a long frame, a scenery load, a
    # busy main thread -- and how many more before it is taken to have
    # gone. A single empty pass happens: the sim pauses, a menu opens, a
    # variable is momentarily unavailable. Stall and gone are deliberately
    # far apart: a stutter this long is common enough, and treating it as
    # a crash tears down the session and every integration for nothing.
    EMPTY_READS_BEFORE_STALL = 8
    EMPTY_READS_BEFORE_GONE = 80

    def _is_paused(self) -> bool:
        """Whether the flight is stopped, or the user is in the menus.

        Read from the two system events SimConnect actually sends -- Paused
        and SimStop, the latter documented as firing when the user is
        navigating the interface -- rather than from a camera-state number,
        because those are renumbered between simulator versions and a magic
        number that means "menu" in one release means a cockpit view in the
        next.

        Deliberately one-sided: it answers no unless there is positive
        evidence. A false yes silences the radio and freezes the flight,
        which is far worse than the thing it is fixing.
        """
        sim = self._sim
        if sim is None:
            return False
        if getattr(sim, "paused", False):
            return True
        # SimStart has to have been seen before its absence means anything.
        if getattr(sim, "running", False):
            self._seen_running = True
            return False
        return self._seen_running

    # How many silences a variable that has never answered gets, while
    # others do, before it is no longer asked. The wrapper waits out its
    # whole timeout for a variable the simulator does not know, on every
    # pass of the rotation; three of the checklist variables are defined
    # here and not measured on a 2024 yet.
    SILENT_BEFORE_MISSING = 5

    def _fetch(self, name: str, attribute: str, kind: str) -> bool:
        """Read one variable and keep it. True if a value came back."""
        if name in self._missing:
            return False
        raw = self._get(name)
        if raw is None:
            # Only a variable that has never answered, and only while the
            # simulator is answering others: one in its menus answers
            # nothing, and that is not everything being missing. Never
            # retire core fast or batched variables on transient stalls.
            if (attribute not in self._values and self._values
                    and name not in self._batch_set
                    and not any(fn == name for fn, _fa, _fk in self._fast)):
                silent = self._silent.get(name, 0) + 1
                self._silent[name] = silent
                if silent >= self.SILENT_BEFORE_MISSING:
                    self._missing.add(name)
                    log.info("simvar %s never answered; no longer asked", name)
            return False
        try:
            self._values[attribute] = self._convert(raw, kind, attribute)
        except Exception:
            log.debug("could not convert %s=%r", name, raw, exc_info=True)
            return False
        return True

    @staticmethod
    def _convert(raw, kind: str, attribute: str):
        if kind == "text":
            return _text(raw)
        if kind == "freq":
            return decode_frequency(raw)
        if kind == "navfreq":
            return decode_nav_frequency(raw)
        if kind == "squawk":
            return decode_squawk(raw)
        if kind == "bool":
            return bool(float(raw))
        if kind == "bool_pct":
            # A two-position control stored in a percent field: MSFS's
            # anti-ice/carb-heat position is a Bool, not 0..100 travel.
            return 100.0 if float(raw) else 0.0
        if kind == "int":
            return int(float(raw))
        if kind == "rad":
            return normalize_angle(float(raw), source_is_radians=True)
        if kind == "signed_rad":
            # A bank, either side of zero, and kept so (the 0-360 wrap
            # above would make a slight left bank 359 degrees). Which side
            # is positive is UNVERIFIED and not relied on: the bank call is
            # about its size.
            return math.degrees(float(raw))
        if kind == "signed_rad_flip":
            # The sim's attitude angles arrive on the FSX-era body
            # convention: pitch positive nose-DOWN, bank positive LEFT
            # bank. The app's convention everywhere is the pilot's --
            # nose-up positive, right-bank positive -- the same one the
            # axis events in _send are negated into. A rotation that
            # read -14 degrees was held for -14 short of the mark, and
            # the pull that never came off is the stall the takeoff
            # ended in; a bank read on the wrong side rolls the level
            # command deeper into the turn.
            return -math.degrees(float(raw))
        if kind == "deg":
            return normalize_angle(float(raw), source_is_radians=False)
        if kind == "axis16k":
            # MSFS Position inputs are signed 16K full scale: -1 left or
            # pushed/forward, +1 right or pulled/aft. Some wrapper paths
            # already answer a ratio; preserve either representation.
            value = float(raw)
            return max(-1.0, min(1.0, value / 16383.0 if abs(value) > 1.5 else value))
        if kind == "pct_ratio":
            # Asked for in "Percent over 100": the honest answer is a
            # fraction, 0.5 being 50 per cent. A magnitude over one can
            # only be a wrapper that answered plain percent anyway.
            value = float(raw)
            return value * 100.0 if abs(value) <= 1.0 else value
        if kind == "pct":
            # Percent-over-100 variables can come back on the 0-16384
            # scale when a wrapper or a version ignores the requested
            # unit; anything over 100 can only be that scale.
            value = float(raw)
            return value / 163.84 if value > 100.0 else value
        if kind == "pct_wide":
            # Same percent-over-100 ambiguity as "pct", except these
            # variables honestly exceed 100 -- a 106% power-off rotor
            # speed, a 170% OEI torque. Only the 0-16384 scale can
            # produce a reading over 200, so that is the divider's
            # threshold.
            value = float(raw)
            return value / 163.84 if value > 200.0 else value
        if kind == "throttle":
            # The throttle lever variable reads back percent x100 on the
            # 2024 SDK's SimConnect -- a 20% lever reports 2000 -- while
            # writes take percent plainly. Anything over 100 can only be
            # that doubled scale.
            value = float(raw)
            return value / 100.0 if value > 100.0 else value
        if kind == "ftpds_nm":
            # Shaft torque arrives in foot-pounds; the state keeps
            # newton-metres, the unit X-Plane's ENGN_TRQ already speaks.
            return float(raw) * 1.35582
        if kind == "condition":
            # The condition lever's three stops as the enum answers
            # them -- 0 cut-off, 1 low idle, 2 high idle -- scaled onto
            # the percent every lever field speaks: 0, 50, 100.
            return min(100.0, max(0.0, float(raw) * 50.0))
        if kind == "fps_kt":
            # The design-performance speeds are asked for in the
            # wrapper's native feet per second; one foot per second is
            # 0.592484 knots (1.94384449 is the metre-per-second factor).
            return float(raw) * 0.592484
        if kind == "ms_kt":
            return float(raw) * 1.94384449
        if kind == "m_ft":
            return float(raw) * 3.28084
        if kind == "rankine_c":
            # ITT and oil temperature arrive in Rankine, the unit the
            # wrapper's table declares; the state keeps Celsius, the
            # unit X-Plane's ENGN_ITT_c already speaks.
            return (float(raw) - 491.67) * 5.0 / 9.0
        return float(raw)

    def _reset_model_caches(self) -> None:
        """Forget per-aircraft write/event/alias state after a model swap.

        A stock SimVar refused for an add-on alias used to stay in
        ``_unwritable`` for the rest of the session, so every later write on
        a stock aeroplane returned False without trying; Request objects in
        ``_writers`` could still point at the old model's definition.
        """
        batch_lock = getattr(self, "_batch_lock", None)
        with batch_lock if batch_lock is not None else contextlib.nullcontext():
            missing = getattr(self, "_missing", None)
            if missing is None:
                self._missing = set()
            else:
                missing.clear()
            for name, factory in (("_batch_send_names", dict),
                                  ("_early_batch_refused", set)):
                coll = getattr(self, name, None)
                if coll is None:
                    setattr(self, name, factory())
                else:
                    coll.clear()
            self._batch_raw = {}
            self._batch_at = 0.0
            self._batch_asked_at = 0.0
            self._batch_consumed_at = 0.0
            self._batch_fails = 0
            self._batch_retry_at = 0.0
            self._batch_backoff_s = 2.0
            self._batch_def_id = None
            self._batch_req_id = None
        state_lock = getattr(self, "_state_lock", None)
        with state_lock if state_lock is not None else contextlib.nullcontext():
            for name, factory in (
                ("_unwritable", set), ("_writers", dict),
                ("_write_send_names", dict), ("_events", dict),
                ("_dead_events", set), ("_event_send_names", dict),
                ("_pending_pushback_refusals", list),
            ):
                coll = getattr(self, name, None)
                if coll is None:
                    setattr(self, name, factory())
                else:
                    coll.clear()
        for name, factory in (("_silent", dict), ("_freq_event_style", dict),
                              ("_switch_writes", dict),
                              ("_text_refreshed_at", dict)):
            coll = getattr(self, name, None)
            if coll is None:
                setattr(self, name, factory())
            else:
                coll.clear()
        self._make_batch()

    @staticmethod
    def _engine_slot(name: str) -> int:
        """The per-engine slot a state attribute belongs to, 0 if scalar."""
        match = re.match(r"^(?:eng|magneto)(\d+)_", name or "")
        if not match:
            return 0
        index = int(match.group(1))
        return index if index > 1 else 0

    def _unavailable_fields(self, state: AircraftState) -> tuple[str, ...]:
        """Attributes this snapshot did not really get from the simulator.

        Mirrors X-Plane's contract: a default on AircraftState is not
        evidence. Fields whose backend value answered are known; derived
        fields are known only when their source answered; per-engine slots
        past the reported engine count are phantom zeros and unavailable.
        """
        values = getattr(self, "_values", {}) or {}
        known = {attr for _name, attr, _kind, _tier in self.REQUESTS
                 if attr in values}
        known.update(("connected", "source", "timestamp", "stalled",
                      "paused", "relocated", "unavailable"))
        if "callsign" in values or ("airline" in values
                                    and "flight_number" in values):
            known.update(("callsign", "tail_number"))
        if "type_code" in values or (
                "title" in values
                and type_from_title(state.title, state.type_code)):
            known.add("type_code")
        if "title" in values or ("surface_type" in values and state.on_ground):
            known.add("on_floats")
        if "transponder_state" in values:
            known.add("transponder_mode")
        for i in range(1, 17):
            if f"magneto{i}_left" in values or f"magneto{i}_right" in values:
                known.add("magneto_pos" if i == 1
                          else f"eng{i}_magneto_pos")
        if any(f"exit{i}_open_pct" in values for i in range(1, 5)):
            known.add("exits_open_pct")
        if "engine_type" in values:
            known.add("is_electric")
        if state.engine_type == 5 and "mixture_pct" in values:
            known.add("condition_pct")
        if state.engine_type == 5:
            for i in range(2, 17):
                if f"eng{i}_mixture_pct" in values:
                    known.add(f"eng{i}_condition_pct")
        if state.prop_rotation_dirs:
            known.add("prop_rotation_dirs")
        cfg = getattr(self, "_aircraft_config", None)
        if cfg is not None:
            for attr_name, cfg_value in (
                    ("service_ceiling_ft",
                     getattr(cfg, "certified_ceiling_ft", 0.0)),
                    ("design_cruise_alt_ft",
                     getattr(cfg, "cruise_alt_ft", 0.0)),
                    ("max_indicated_kt", getattr(cfg, "max_indicated_kt", 0.0)),
                    ("flap_max_kt", getattr(cfg, "flap_max_kt", 0.0)),
                    ("gear_max_kt", getattr(cfg, "gear_max_kt", 0.0)),
                    ("max_rated_rpm", getattr(cfg, "max_rated_rpm", 0.0))):
                if cfg_value > 0.0:
                    known.add(attr_name)
            if getattr(cfg, "max_mach", 0.0) > 0.0:
                known.add("mach_max_operate")
        count = max(0, int(getattr(state, "engine_count", 0) or 0))
        known = {name for name in known
                 if (slot := self._engine_slot(name)) == 0
                 or slot <= count}
        return tuple(f.name for f in fields(AircraftState)
                     if f.name not in known)

    @staticmethod
    def _derive(state: AircraftState) -> None:
        """Fill in what the sim does not report directly."""
        if not state.type_code or len(state.type_code) > 4:
            derived = type_from_title(state.title, state.type_code)
            if derived:
                state.type_code = derived
        from ..atc.aircraft_class import canonical_type
        state.type_code = canonical_type(state.type_code)

        # ATC_ID is the tail number; the airline callsign has to be rebuilt
        # from the airline and flight number when the aircraft is a liveried
        # airliner rather than a private registration.
        state.tail_number = state.callsign
        if state.airline and state.flight_number:
            state.callsign = _radio_callsign(
                state.callsign, state.airline, state.flight_number,
                state.type_code)

        # A float-fitted variant reports the landplane's own code -- a
        # C172 on floats is still "C172" -- so the title's word and the
        # surface the gear rests on are the evidence it is an amphibian.
        state.on_floats = (floats_said(state.title)
                           or (state.surface_type == 2 and state.on_ground))

        if state.track_true is None or "track_true" in getattr(state, "unavailable", ()):
            state.track_true = state.heading_true
        if state.altitude_agl_ft <= 0 and state.on_ground:
            state.altitude_agl_ft = 0.0
        # X-Plane's transponder has a "mode" alongside its state; here the
        # two are the same dial.
        state.transponder_mode = state.transponder_state

        # A combustion index past the reported engine count still answers
        # on SimConnect -- a False naming an engine that is not there,
        # which the engine watch reads as the failure that never
        # happened. The lever and gauge indexes answer the same phantom
        # way: a twin's :3 throttle reports 0 forever, which a checklist
        # would check as a third engine's lever. Only slots inside the
        # count are engines; the rest are unpublished, and unpublished
        # is None. And where the count itself never answered, no index
        # past the first is trusted at all.
        for i in range(2, 17):
            if not state.engine_count or i > state.engine_count:
                for attr in _PER_ENGINE_ATTRS:
                    setattr(state, attr.format(i=i), None)

        # The piston key's five stops from its two magneto switches and
        # the starter: off, left, right, both, and start while it cranks
        # -- the enum X-Plane's ignition_key answers with one read.
        for i in range(1, 17):
            left = getattr(state, f"magneto{i}_left", None)
            right = getattr(state, f"magneto{i}_right", None)
            if left is not None or right is not None:
                pos = (1 if left else 0) + (2 if right else 0)
                setattr(state,
                        "magneto_pos" if i == 1 else f"eng{i}_magneto_pos",
                        pos)
        if state.starter_active and state.magneto_pos is not None:
            state.magneto_pos = 4

        # The doors' single figure: how open the most-open exit is.
        exits = [p for p in (state.exit1_open_pct, state.exit2_open_pct,
                             state.exit3_open_pct, state.exit4_open_pct)
                 if p is not None]
        if exits:
            state.exits_open_pct = max(exits)

    # ------------------------------------------------------------------
    # writing back: the panel is a radio too
    # ------------------------------------------------------------------

    def _event(self, name: bytes):
        """Map a SimConnect event once, and keep it.

        A name this simulator does not know comes back as None from the
        wrapper, which is remembered as None rather than asked for again --
        ``COM_RADIO_SET_HZ`` does not exist on every version and the fallback
        has to be decided once, not on every keystroke.
        """
        state_lock = getattr(self, "_state_lock", None)
        with state_lock if state_lock is not None else contextlib.nullcontext():
            if name in self._dead_events:
                return None
            if name in self._events:
                return self._events[name]
        sim = self._sim
        found = None
        if sim is not None:
            try:
                found = sim.map_to_sim_event(name)
            except Exception as exc:
                log.debug("could not map event %s: %s", name, exc)
        with state_lock if state_lock is not None else contextlib.nullcontext():
            if name in self._dead_events:
                return None
            self._events[name] = found
        return found

    # The signed surface-axis events. SimConnect's axis events answer
    # the surface's own sign: a positive ELEVATOR_SET drives ELEVATOR
    # POSITION negative -- down. The app's convention everywhere is a
    # pull or a right-wing demand being positive, so the value is
    # turned round at the wire: what the model receives then means
    # what the writer meant on either simulator.
    _AXIS_EVENTS = frozenset((
        b"ELEVATOR_SET", b"AXIS_ELEVATOR_SET",
        b"AILERON_SET", b"AXIS_AILERONS_SET",
        b"RUDDER_SET", b"AXIS_RUDDER_SET",
        b"STEERING_SET", b"AXIS_STEERING_SET",
        b"AXIS_CYCLIC_LATERAL_SET", b"AXIS_CYCLIC_LONGITUDINAL_SET",
        b"ROTOR_AXIS_TAIL_ROTOR_SET",
    ))

    def _send(self, name: bytes, value: int) -> bool:
        # The legacy left/right names are Meridian's cross-sim abstraction.
        # MSFS 2024's documented modular-pneumatics event takes the pack
        # index as parameter zero and the desired state as parameter one.
        if name in (b"PACK_LEFT_SET", b"PACK_RIGHT_SET"):
            pack_index = 1 if name == b"PACK_LEFT_SET" else 2
            return self._send_ex(
                b"PNEUMATICS_PACK_SET", (pack_index, int(bool(value))))
        state_lock = getattr(self, "_state_lock", None)
        with state_lock if state_lock is not None else contextlib.nullcontext():
            if name in self._dead_events:
                return False
        event = self._event(name)
        sim = self._sim
        if event is None or sim is None:
            return False
        if name in self._AXIS_EVENTS:
            value = -value
        try:
            from SimConnect.Enum import DWORD
        except Exception:                              # pragma: no cover
            try:
                from ctypes import c_ulong as DWORD
            except Exception:
                return False
        try:
            sent = bool(sim.send_event(
                event, DWORD(int(value) & 0xFFFFFFFF)))
        except Exception as exc:
            log.debug("event %s failed: %s", name, exc)
            return False
        if sent:
            # MapClientEventToSimEvent accepts any string and transmit is
            # fire-and-forget, so a name the simulator does not have
            # still answers True here. The refusal comes back on the pump
            # against this send's id; recording it is what lets the next
            # call reach its fallback event instead of "succeeding" again.
            try:
                send_id = ctypes.c_uint32(0)
                sim.dll.GetLastSentPacketID(
                    sim.hSimConnect, ctypes.byref(send_id))
                if send_id.value:
                    with state_lock if state_lock is not None else contextlib.nullcontext():
                        self._event_send_names[int(send_id.value)] = name
            except Exception:
                pass
        return sent

    def _send_ex(self, name: bytes, values: tuple[int, ...]) -> bool:
        """Send a key event whose signature takes more than one DWORD.

        MSFS 2024 exposes the multi-parameter form through
        TransmitClientEvent_EX1; the Python wrapper's send_event helper
        can only carry the first parameter. Axis thrust-vector control is
        one such event: parameter zero is the engine index and parameter
        one the 0-16383 axis value.
        """
        state_lock = getattr(self, "_state_lock", None)
        with state_lock if state_lock is not None else contextlib.nullcontext():
            if name in self._dead_events:
                return False
        event = self._event(name)
        sim = self._sim
        dll = getattr(sim, "dll", None) if sim is not None else None
        transmit = getattr(dll, "TransmitClientEvent_EX1", None) if dll is not None else None
        if event is None or sim is None or transmit is None:
            return False
        padded = tuple(int(v) & 0xFFFFFFFF for v in values[:5])
        padded += (0,) * (5 - len(padded))
        try:
            result = transmit(
                sim.hSimConnect, 0, event.value,
                1, 0x10, *padded)
        except Exception as exc:
            log.debug("event %s failed: %s", name, exc)
            return False
        if result != 0:
            with state_lock if state_lock is not None else contextlib.nullcontext():
                self._dead_events.add(name)
            return False
        return True

    # Which event sets which radio, in both the Hz and the BCD form.
    _COM_EVENTS: dict[tuple[int, bool], tuple[bytes, bytes]] = {
        (1, False): (b"COM_RADIO_SET_HZ", b"COM_RADIO_SET"),
        (1, True): (b"COM_STBY_RADIO_SET_HZ", b"COM_STBY_RADIO_SET"),
        (2, False): (b"COM2_RADIO_SET_HZ", b"COM2_RADIO_SET"),
        (2, True): (b"COM2_STBY_RADIO_SET_HZ", b"COM2_STBY_RADIO_SET"),
    }

    # The simulator variable each radio reads back from, so a write can be
    # checked rather than assumed.
    _COM_VARIABLES: dict[tuple[int, bool], str] = {
        (1, False): "COM_ACTIVE_FREQUENCY:1",
        (1, True): "COM_STANDBY_FREQUENCY:1",
        (2, False): "COM_ACTIVE_FREQUENCY:2",
        (2, True): "COM_STANDBY_FREQUENCY:2",
    }

    # How long to wait for a radio to show the frequency that was just sent
    # to it, while working out which event this simulator understands.
    CONFIRM_S = 1.2
    CONFIRM_STEP_S = 0.15

    def set_com(self, mhz: float, radio: int = 1, standby: bool = False) -> bool:
        """Put a frequency into the aircraft's radio.

        There are two events for this and no way to ask which one a
        simulator has. Sending an event it does not recognise is not an
        error: the call succeeds, the exception arrives later on a channel
        nothing here is reading, and the radio simply does not move. So the
        first write to each radio is *checked* -- sent, then read back -- and
        the encoding that actually moved the needle is remembered for the
        rest of the session.

        Per radio, and per active-versus-standby, because they genuinely
        differ: MSFS 2024 takes ``COM_RADIO_SET_HZ`` for the active frequency
        and does not know ``COM_STBY_RADIO_SET_HZ`` at all. One flag learned
        from the active radio is how the standby quietly stopped working.

        The Hz form is tried first wherever it is not yet known, because it
        is the only one that can express an 8.33 kHz channel; the packed BCD
        fallback is a 25 kHz event and rounds to the nearest channel it can
        say.
        """
        if not self._connected:
            return False
        try:
            value = float(mhz)
        except (TypeError, ValueError):
            return False
        if not (118.0 <= value <= 136.999):
            return False

        key = (int(radio), bool(standby))
        hz_event, bcd_event = self._COM_EVENTS.get(key, (b"", b""))
        if not hz_event:
            return False

        # The BCD events name a channel only to the 25 kHz grid; an 8.33
        # channel they cannot say would land on the nearest one it can.
        # Refusing is the honest answer -- a wrong frequency tuned "to be
        # helpful" is a clearance heard on the wrong radio.
        bcdable = round(value * 1000) % 25 == 0

        known = self._freq_event_style.get(key)
        if known == "hz":
            return self._send(hz_event, encode_hz(value))
        if known == "bcd":
            if not bcdable:
                return bool(
                    standby and self._wasm_bridge is not None
                    and getattr(self._wasm_bridge, "available", False)
                    and self._wasm_bridge.set_com_standby_hz(
                        encode_hz(value), radio=int(radio)))
            packed = encode_bcd16(value)
            return bool(packed) and self._send(bcd_event, packed)

        # Not known yet: try each and see which one the radio obeys.
        #
        # A radio that is already on the wanted frequency teaches nothing --
        # it reads back correctly whether or not the event did anything, and
        # believing that is how the standby radio came to be "learned" from a
        # write that never landed. So the probe is skipped, the event is sent
        # anyway because it costs nothing, and the next tune to a different
        # frequency is what settles the question.
        if self._reads(key, value):
            self._send(hz_event, encode_hz(value))
            return True

        if self._send(hz_event, encode_hz(value)) and self._took(key, value):
            self._freq_event_style[key] = "hz"
            return True
        if bcdable:
            packed = encode_bcd16(value)
            if packed and self._send(bcd_event, packed) \
                    and self._took(key, value):
                self._freq_event_style[key] = "bcd"
                return True
        return bool(
            standby and self._wasm_bridge is not None
            and getattr(self._wasm_bridge, "available", False)
            and self._wasm_bridge.set_com_standby_hz(
                encode_hz(value), radio=int(radio))
            and self._took(key, value))

    def _reads(self, key: tuple[int, bool], wanted: float) -> bool:
        """Whether a radio is already showing a frequency (8.33 kHz aware)."""
        name = self._COM_VARIABLES.get(key, "")
        if not name:
            return False
        found = decode_frequency(self._get_live(name))
        return bool(found) and abs(found - wanted) < 0.002

    def _took(self, key: tuple[int, bool], wanted: float) -> bool:
        """Whether the radio actually moved to the frequency just sent.

        Uses a 2 kHz tolerance so adjacent 8.33 kHz channels never masquerade
        as a successful tune.
        """
        name = self._COM_VARIABLES.get(key, "")
        if not name:
            return False
        deadline = time.monotonic() + self.CONFIRM_S
        while time.monotonic() < deadline:
            time.sleep(self.CONFIRM_STEP_S)
            found = decode_frequency(self._get_live(name))
            if found and abs(found - wanted) < 0.002:
                return True
        return False

    # A tug's longest reasonable trip to the aeroplane. Asked again inside
    # this window the toggle undoes whatever it started; outside it a tug
    # that never showed is plainly not coming and the ask is made again.
    PUSH_ASK_S = MsfsPushback.PUSH_ASK_S

    def _pushback_controller(self) -> MsfsPushback:
        """The pushback state machine, with this source's compatibility attrs.

        Tests and a few embeddings construct the source with ``__new__`` and
        then write the historical ``_push_sent_at``/``_push_mode`` fields
        directly. The controller is therefore reseated from those fields at
        each public boundary rather than hidden behind them; a mode field that
        does not exist still means the older, evidence-based stop semantics.
        """
        ctl = self.__dict__.get("_pushback_ctl")
        if ctl is None:
            ctl = MsfsPushback(
                lambda event, value=0: self._send(event, value))
            self.__dict__["_pushback_ctl"] = ctl
        ctl.sent_at = self.__dict__.get("_push_sent_at", float("-inf"))
        ctl.mode = self.__dict__.get("_push_mode", "")
        ctl.mode_tracked = "_push_mode" in self.__dict__
        return ctl

    def _sync_pushback_controller(self, ctl: MsfsPushback) -> None:
        self._push_sent_at = ctl.sent_at
        if ctl.mode_tracked or "_push_mode" in self.__dict__:
            self._push_mode = ctl.mode

    @staticmethod
    def _pushback_activity(state) -> bool:
        """Positive evidence that MSFS's stock pushback is still active.

        The state enum is the direct answer where it exists. WAIT and
        ATTACHED cover the physical airport-service tug, and backwards
        motion is the fallback for a simulator/build whose service enum
        never answers. Forward creep at the stand is deliberately not
        evidence: treating it as the push would keep steering corrections
        -- themselves tug triggers -- firing forever.
        """
        if state is None:
            return False
        if bool(getattr(state, "pushback_wait", False)
                or getattr(state, "pushback_attached", False)):
            return True
        try:
            if getattr(state, "pushback_state", None) in (0, 1, 2):
                return True
        except Exception:
            pass
        if not bool(getattr(state, "on_ground", True)):
            return False
        try:
            gs = abs(float(getattr(state, "ground_speed_kt", 0.0) or 0.0))
            if gs < 0.25:
                return False
            heading = getattr(state, "heading_true", None)
            track = getattr(state, "track_true", None)
            if heading is None or track is None:
                return False
            backwards = (float(heading) + 180.0) % 360.0
            error = abs(((float(track) - backwards + 540.0) % 360.0) - 180.0)
            return error <= 75.0
        except (TypeError, ValueError, OverflowError):
            return False

    def gpu(self, on: bool) -> bool:
        """External power for the cold aeroplane via documented Key Events."""
        if self._send(b"SET_EXTERNAL_POWER", 1 if on else 0):
            return True
        current = self._values.get("external_power_on")
        if current is not None and bool(current) == bool(on):
            return True
        return self._send(b"TOGGLE_EXTERNAL_POWER", 0)

    def _drain_pushback_refusals(self) -> None:
        """Process pushback event refusals recorded by the dispatch thread."""
        state_lock = getattr(self, "_state_lock", None)
        with state_lock if state_lock is not None else contextlib.nullcontext():
            pending = getattr(self, "_pending_pushback_refusals", None)
            if not pending:
                return
            events = list(pending)
            pending.clear()
        pushback = self._pushback_controller()
        for event in events:
            pushback.note_refused(event)
        self._sync_pushback_controller(pushback)

    def pushback(self, direction="straight", heading=None) -> bool:
        """Start the simulator's own pushback in the briefed direction.

        The mechanics live in :class:`MsfsPushback`: one owned stock-push
        toggle for motion, closed-loop ``KEY_TUG_HEADING`` steering where a
        release heading is known, and no duplicate ask while a push is owed.
        """
        if not self._connected:
            return False
        self._drain_pushback_refusals()
        state = self._state
        ctl = self._pushback_controller()
        try:
            from ..atc.tailwheel import is_tailwheel
            tailwheel = is_tailwheel(state)
        except Exception:
            tailwheel = False
        started = ctl.start(
            direction=direction,
            heading=heading,
            current_heading=getattr(state, "heading_true", None),
            wait=bool(getattr(state, "pushback_wait", False)),
            attached=bool(getattr(state, "pushback_attached", False)),
            active=self._pushback_activity(state),
            tailwheel=tailwheel)
        self._sync_pushback_controller(ctl)
        return bool(started)

    def pushback_stop(self) -> bool:
        """Let the tug go, by the mechanism that started it.

        ``TOGGLE_PUSHBACK`` is sent only for a legacy toggle this source
        started (or the explicit no-mode compatibility case), never on top
        of GSX or another pushback implementation.
        """
        if not self._connected:
            return False
        self._drain_pushback_refusals()
        state = getattr(self, "_state", None)
        ctl = self._pushback_controller()
        stopped = ctl.stop(
            wait=bool(getattr(state, "pushback_wait", False)),
            attached=bool(getattr(state, "pushback_attached", False)))
        self._sync_pushback_controller(ctl)
        return bool(stopped)

    def swap_com(self, radio: int = 1) -> bool:
        """Swap active and standby, the way the button on the radio does."""
        if not self._connected:
            return False
        name = b"COM_STBY_RADIO_SWAP" if int(radio) == 1 else b"COM2_RADIO_SWAP"
        return self._send(name, 0)

    # Which event sets which NAV radio, in both the Hz and the BCD form.
    # UNVERIFIED against a running simulator: the names are the SDK's
    # (NAV1_RADIO_SET_HZ takes whole Hz, NAV1_RADIO_SET the BCD16 packing
    # with the leading "1" implied, so it only reaches the 108-117.95 MHz
    # band). The same learn-once-and-verify pattern as set_com applies.
    _NAV_EVENTS: dict[int, tuple[bytes, bytes]] = {
        1: (b"NAV1_RADIO_SET_HZ", b"NAV1_RADIO_SET"),
        2: (b"NAV2_RADIO_SET_HZ", b"NAV2_RADIO_SET"),
    }

    _NAV_VARIABLES: dict[int, str] = {
        1: "NAV_ACTIVE_FREQUENCY:1",
        2: "NAV_ACTIVE_FREQUENCY:2",
    }

    def set_nav(self, mhz: float, radio: int = 1) -> bool:
        """Put a frequency into the aircraft's NAV radio.

        VOR, localizer and -- where the band is tuned -- NDB, in MHz. The
        Hz event is tried first because it is the only one that can say an
        NDB frequency; the BCD one is the fallback for the 108-117.95 MHz
        band. Whether it took is read back off ``NAV ACTIVE FREQUENCY``,
        not assumed, exactly as the COM radios are.
        """
        if not self._connected:
            return False
        try:
            value = float(mhz)
        except (TypeError, ValueError):
            return False
        # The NAV receiver's band only: an NDB frequency fed to a VOR
        # tuner is a write the simulator takes and nothing tunes, so it
        # is refused here and the caller reaches for ``set_adf``.
        if not (108.0 <= value <= 117.95):
            return False

        pair = self._NAV_EVENTS.get(int(radio))
        variable = self._NAV_VARIABLES.get(int(radio), "")
        if pair is None or not variable:
            return False
        hz_event, bcd_event = pair
        key = ("nav", int(radio))

        known = self._freq_event_style.get(key)
        if known == "hz":
            return self._send(hz_event, round(value * 1_000_000.0))
        if known == "bcd":
            packed = encode_bcd16(value)
            return bool(packed) and self._send(bcd_event, packed)

        if self._nav_reads(variable, value):
            self._send(hz_event, round(value * 1_000_000.0))
            return True
        if self._send(hz_event, round(value * 1_000_000.0)) \
                and self._nav_took(variable, value):
            self._freq_event_style[key] = "hz"
            return True
        packed = encode_bcd16(value)
        if packed and self._send(bcd_event, packed) \
                and self._nav_took(variable, value):
            self._freq_event_style[key] = "bcd"
            return True
        return False

    def _nav_reads(self, variable: str, wanted: float) -> bool:
        """Whether the NAV radio is already showing a frequency."""
        found = decode_nav_frequency(self._get_live(variable))
        return bool(found) and abs(found - wanted) < 0.005

    def _nav_took(self, variable: str, wanted: float) -> bool:
        """Whether the NAV radio moved to the frequency just sent."""
        deadline = time.monotonic() + self.CONFIRM_S
        while time.monotonic() < deadline:
            time.sleep(self.CONFIRM_STEP_S)
            found = decode_nav_frequency(self._get_live(variable))
            if found and abs(found - wanted) < 0.005:
                return True
        return False

    def set_adf(self, khz: float, radio: int = 1) -> bool:
        """Tune an NDB on the ADF, where set_nav cannot reach.

        NDB frequencies are kilohertz -- 190 to 1750 for the published
        beacons -- and the NAV radios cannot tune them; only the ADF
        receiver can, through its own event.
        """
        if not self._connected:
            return False
        try:
            value = float(khz)
        except (TypeError, ValueError):
            return False
        if not (190.0 <= value <= 1750.0) or int(radio) != 1:
            return False
        return self._send(b"ADF_COMPLETE_SET",
                          encode_bcd32(value * 10000.0))

    # How long a toggle write is trusted as in-flight before re-reading the
    # cached state. Longer than a telemetry tick so repeated writes from a
    # control loop before the next refresh do not toggle the switch back off.
    SWITCH_WRITE_HOLD_S = 2.0

    def _switch_pending(self) -> dict:
        pending = getattr(self, "_switch_writes", None)
        if pending is None:
            pending = self._switch_writes = {}
        return pending

    def _live_switch_value(self, name: str) -> bool | None:
        """Read a switch's live state, or None when the sim cannot be asked."""
        if (getattr(self, "_requests", None) is None
                or getattr(self, "_sim", None) is None):
            return None
        try:
            raw = self._get_live(name)
        except Exception:
            return None
        if raw is None:
            return None
        try:
            return bool(float(raw))
        except (TypeError, ValueError):
            return None

    def _toggle_switch(self, target: str, request_name: str, attr: str,
                       state, want: bool, event: bytes) -> bool:
        """Send a toggle event only if the switch is not already there.

        Reads the live SimVar where a SimConnect session exists, falls back
        to the cached state, and remembers a just-sent desired state so a
        second identical write before the next telemetry refresh is a no-op
        rather than a second toggle turning the switch off again.
        """
        pending = self._switch_pending()
        now = time.monotonic()
        prior = pending.get(target)
        if prior is not None:
            desired, at = prior
            if now - at >= self.SWITCH_WRITE_HOLD_S:
                pending.pop(target, None)
            elif desired == want:
                return True
        current = getattr(state, attr, None)
        if current is not None and bool(current) == want:
            pending.pop(target, None)
            return True
        # Cached state says the switch needs changing (or never answered):
        # confirm live where the session can be asked before toggling, so a
        # just-landed write is not toggled straight back off.
        live = self._live_switch_value(request_name)
        if live is not None:
            if live == want:
                pending.pop(target, None)
                return True
            current = live
        if current is None:
            return False
        if not self._send(event, 0):
            return False
        pending[target] = (want, now)
        return True

    def _set_via_key_event(self, target: str, value: float) -> bool | None:
        """Route read-only MSFS switches through documented Key Events.

        MSFS 2024 rejects direct SetDataOnSimObject writes on these switches
        with SIMCONNECT_EXCEPTION_DATA_ERROR asynchronously, masking caller
        fallbacks and breaking checklist verification. Returns None when the
        variable should use normal SetDataOnSimObject.
        """
        want = bool(value)
        state = self._state
        if target == "THRUST VECTOR RATIO":
            ratio = max(0.0, min(1.0, float(value)))
            return self._send_ex(
                b"AXIS_THRUST_VECTOR_HORIZONTAL_SET",
                (0, int(round(ratio * 16383.0))))
        if target == "EXTERNAL POWER ON:1":
            return self.gpu(want)
        if target == "CABIN SEATBELTS ALERT SWITCH":
            return self._toggle_switch(
                target, "CABIN_SEATBELTS_ALERT_SWITCH",
                "seatbelt_sign", state, want,
                b"CABIN_SEATBELTS_ALERT_SWITCH_TOGGLE")
        if target.startswith("FUEL TANK SELECTOR:"):
            suffix = target.rsplit(":", 1)[1]
            if suffix.isdigit():
                idx = int(suffix)
                if 1 <= idx <= 4:
                    ev = (b"FUEL_SELECTOR_SET" if idx == 1
                          else f"FUEL_SELECTOR_{idx}_SET".encode("ascii"))
                    return self._send(ev, int(round(value)))
            return None
        if target.startswith("GENERAL ENG FUEL PUMP SWITCH:"):
            suffix = target.rsplit(":", 1)[1]
            if suffix.isdigit():
                idx = int(suffix)
                if 1 <= idx <= 4:
                    attr = ("fuel_pump_on" if idx == 1
                            else f"eng{idx}_fuel_pump_on")
                    return self._toggle_switch(
                        target,
                        f"GENERAL_ENG_FUEL_PUMP_SWITCH:{idx}",
                        attr, state, want,
                        f"TOGGLE_ELECT_FUEL_PUMP{idx}".encode("ascii"))
            return None
        if target.startswith("GENERAL ENG GENERATOR SWITCH:"):
            suffix = target.rsplit(":", 1)[1]
            if suffix.isdigit():
                idx = int(suffix)
                if 1 <= idx <= 4:
                    attr = ("generator_on" if idx == 1
                            else f"eng{idx}_generator_on")
                    return self._toggle_switch(
                        target,
                        f"GENERAL_ENG_GENERATOR_SWITCH:{idx}",
                        attr, state, want,
                        f"TOGGLE_ALTERNATOR{idx}".encode("ascii"))
            return None
        if target == "APU GENERATOR SWITCH":
            return self._toggle_switch(
                target, "APU_GENERATOR_SWITCH", "apu_gen_on", state, want,
                b"APU_GENERATOR_SWITCH_TOGGLE")
        if target == "BLEED AIR APU":
            return self._toggle_switch(
                target, "BLEED_AIR_APU", "apu_bleed_on", state, want,
                b"APU_BLEED_AIR_SOURCE_TOGGLE")
        if target == "ANTISKID BRAKES ACTIVE":
            return self._toggle_switch(
                target, "ANTISKID_BRAKES_ACTIVE", "antiskid_on", state, want,
                b"ANTISKID_BRAKES_TOGGLE")
        if target.startswith("GENERAL ENG MASTER ALTERNATOR:"):
            suffix = target.rsplit(":", 1)[1]
            if suffix.isdigit():
                idx = int(suffix)
                if 1 <= idx <= 4:
                    return self._send(b"ALTERNATOR_ON" if want else b"ALTERNATOR_OFF", idx)
            return None
        if target.startswith("TURB ENG IGNITION SWITCH:"):
            suffix = target.rsplit(":", 1)[1]
            if suffix.isdigit():
                idx = int(suffix)
                if 1 <= idx <= 4:
                    attr = ("ignition_on" if idx == 1
                            else f"eng{idx}_ignition_on")
                    if idx != 1:
                        return self._send(
                            f"TURBINE_IGNITION_SWITCH_SET{idx}".encode("ascii"),
                            int(round(value)))
                    return self._toggle_switch(
                        target,
                        "TURB_ENG_IGNITION_SWITCH:1",
                        attr, state, want,
                        b"TURBINE_IGNITION_SWITCH_TOGGLE")
            return None
        return None

    def set_squawk(self, code: str) -> bool:
        """Set the transponder, so an assigned code is dialled in for you."""
        if not self._connected:
            return False
        packed = encode_squawk(code)
        if not packed and str(code).strip("0"):
            return False
        return self._send(b"XPNDR_SET", packed)

    def set_variable(self, name: str, value: float,
                     unit: str = "Number") -> bool:
        """Write a simulation variable, local variable, input event, or RPN expression."""
        if not self._connected:
            return False
        raw_name = str(name or "")
        # Resolve add-on alias BEFORE checking/recording _unwritable so repeated
        # writes using the original wire name hit the cache accurately.
        target = MSFS_ALIASES.get(self._model, {}).get(raw_name, raw_name)
        state_lock = getattr(self, "_state_lock", None)
        with state_lock if state_lock is not None else contextlib.nullcontext():
            if raw_name in self._unwritable or target in self._unwritable:
                return False
        if target.startswith(("RPN:", "rpn:")):
            return self.execute_rpn(target[4:])
        if target.startswith(("B:", "b:")):
            ie = getattr(self, "_input_event_bridge", None)
            if (ie is not None and getattr(ie, "available", False)
                    and ie.write(target, float(value))):
                return True
            return bool(self.execute_rpn(f"{float(value)} (>{target})"))
        if target.startswith(("H:", "h:")):
            wasm = getattr(self, "_wasm_bridge", None)
            if wasm is not None and getattr(wasm, "available", False):
                return bool(wasm.execute_rpn(f"(>{target})"))
            return False
        sim = self._sim
        if sim is None:
            if target.startswith(("L:", "l:", "H:", "h:")):
                wasm = getattr(self, "_wasm_bridge", None)
                if wasm is not None and getattr(wasm, "available", False):
                    if target.startswith(("H:", "h:")):
                        return bool(wasm.execute_rpn(f"(>{target})"))
                    return bool(wasm.write(target[2:], float(value)))
            return False
        if not target.startswith(
                ("L:", "l:", "B:", "b:", "H:", "h:", "RPN:", "rpn:")):
            handled = self._set_via_key_event(target, float(value))
            if handled is not None:
                return handled
        try:
            from SimConnect import Request
        except ImportError:
            return False
        writer_key = (target, unit)
        with state_lock if state_lock is not None else contextlib.nullcontext():
            writer = self._writers.get(writer_key)
        if writer is None:
            writer = Request((target.encode(), unit.encode()), sim,
                             _dec=target, _settable=True)
            with state_lock if state_lock is not None else contextlib.nullcontext():
                self._writers[writer_key] = writer
        try:
            writer.value = float(value)
            try:
                send_id = ctypes.c_uint32(0)
                sim.dll.GetLastSentPacketID(
                    sim.hSimConnect, ctypes.byref(send_id))
                if send_id.value:
                    with state_lock if state_lock is not None else contextlib.nullcontext():
                        self._write_send_names[int(send_id.value)] = target
            except Exception:
                pass
            if getattr(writer, "defined", False):
                return True
            # Fallback to WASM bridge for L:/H: variables when SimConnect refuses definition
            if target.startswith(("L:", "l:", "H:", "h:")):
                wasm = getattr(self, "_wasm_bridge", None)
                if wasm is not None and getattr(wasm, "available", False):
                    ok = (wasm.execute_rpn(f"(>{target})")
                          if target.startswith(("H:", "h:"))
                          else wasm.write(target[2:], float(value)))
                    if ok:
                        return True
            with state_lock if state_lock is not None else contextlib.nullcontext():
                self._unwritable.add(target)
                if target != raw_name:
                    self._unwritable.add(raw_name)
                self._writers.pop(writer_key, None)
            return False
        except Exception as exc:
            log.debug("simvar write %s failed: %s", target, exc)
            if target.startswith(("L:", "l:", "H:", "h:")):
                wasm = getattr(self, "_wasm_bridge", None)
                if wasm is not None and getattr(wasm, "available", False):
                    ok = (wasm.execute_rpn(f"(>{target})")
                          if target.startswith(("H:", "h:"))
                          else wasm.write(target[2:], float(value)))
                    if ok:
                        return True
            with state_lock if state_lock is not None else contextlib.nullcontext():
                self._unwritable.add(target)
                if target != raw_name:
                    self._unwritable.add(raw_name)
                self._writers.pop(writer_key, None)
            return False

    # ------------------------------------------------------------------
    # the plan the simulator itself is flying
    # ------------------------------------------------------------------

    # The request ID "FlightPlan" answers are asked for under. Any value no
    # other request uses would do; this one is the word's own letters.
    _FLIGHT_PLAN_REQUEST_ID = 0x464C4E          # "FLN"

    def _capture_system_state(self, sim) -> None:
        """Keep system-state replies instead of printing them.

        The wrapper routes ``SIMCONNECT_RECV_ID_SYSTEM_STATE`` to
        ``handle_state_event``, which it writes as a demonstration
        (``print``) and forgets. The reply to a ``RequestSystemState``
        call is the only way to learn the loaded plan's path, so the
        handler is wrapped on this session and the string kept by request
        ID until :meth:`loaded_flight_plan` comes back for it.
        """
        original = getattr(sim, "handle_state_event", None)
        if original is None or getattr(original, "_meridian_captured", False):
            return
        keep = self._system_state
        lock = self._system_state_lock

        def capture(state):
            try:
                text = bytes(state.szString).split(b"\x00", 1)[0].decode(
                    "utf-8", errors="replace")
                with lock:
                    keep[int(state.dwRequestID)] = text
            except Exception:
                pass
            return original(state)

        capture._meridian_captured = True
        sim.handle_state_event = capture

    # How long to wait for the FlightPlan reply. It normally comes back on
    # the next frame's dispatch, but a first request on a session can take
    # a moment; two seconds is long enough to have an answer without making
    # the situation loop noticeably late.
    _SYSTEM_STATE_WAIT_S = 2.0
    # A route-module answer is same-process client data and normally arrives
    # on the next dispatch. One second distinguishes an absent module from a
    # slow one without making the legacy .pln fallback noticeably late.
    _PLANNED_ROUTE_PROBE_S = 1.0

    def loaded_flight_plan(self) -> str | None:
        """The path of the flight plan the simulator has loaded, or "".

        ``RequestSystemState("FlightPlan")`` is the documented way to ask:
        the reply's ``szString`` carries the full path of the active .pln,
        which is "" when none is loaded. The reply is asynchronous -- it
        arrives on the wrapper's dispatch thread -- so this waits briefly
        for it, and returns None rather than an empty path when the
        simulator never answered (an old SimConnect, a blocked session).
        "" and None are deliberately different: "" is "no plan", None is
        "no answer".
        """
        sim = self._sim
        if not self._connected or sim is None:
            return None
        request_id = self._FLIGHT_PLAN_REQUEST_ID
        with self._system_state_lock:
            self._system_state.pop(request_id, None)
        try:
            hr = sim.dll.RequestSystemState(
                sim.hSimConnect, request_id, b"FlightPlan")
        except Exception:
            log.debug("RequestSystemState failed", exc_info=True)
            return None
        if not sim.IsHR(hr, 0):
            return None
        deadline = time.monotonic() + self._SYSTEM_STATE_WAIT_S
        while time.monotonic() < deadline:
            with self._system_state_lock:
                found = self._system_state.pop(request_id, None)
            if found is not None:
                return found
            if not self._connected:
                return None
            time.sleep(0.05)
        return None

    def _request_legacy_flight_plan(self) -> bool:
        """Ask the documented system-state path for the active ``.pln``."""
        sim = self._sim
        if not self._connected or sim is None:
            return False
        request_id = self._FLIGHT_PLAN_REQUEST_ID
        with self._system_state_lock:
            # A late answer to the previous request is not this request's.
            self._system_state.pop(request_id, None)
        try:
            hr = sim.dll.RequestSystemState(
                sim.hSimConnect, request_id, b"FlightPlan")
        except Exception:
            log.debug("RequestSystemState failed", exc_info=True)
            return False
        return bool(sim.IsHR(hr, 0))

    def request_flight_plan(self) -> bool:
        """Ask for the active plan without waiting for the answer.

        MSFS 2024's live EFB route is the better answer where the optional
        WASM route module is present: it sees a world-map/EFB plan whether or
        not it was ever saved as a ``.pln``. Client-data areas can be opened
        even when that module is absent, though, so a request that receives
        no packet is not evidence by itself. ``flight_plan_reply`` gives the
        modern answer a short grace period and then falls back to the
        documented ``RequestSystemState`` path for MSFS 2020 or an older
        package.
        """
        self._flight_plan_modern = False
        self._flight_plan_modern_at = 0.0
        self._flight_plan_legacy_sent = False
        wasm = getattr(self, "_wasm_bridge", None)
        if self._connected and wasm is not None \
                and getattr(wasm, "available", False):
            try:
                if wasm.request_planned_route():
                    self._flight_plan_modern = True
                    self._flight_plan_modern_at = time.monotonic()
                    return True
            except Exception:
                log.debug("the planned-route request raised", exc_info=True)
        return self._request_legacy_flight_plan()

    def flight_plan_reply(self):
        """The newest captured flight-plan reply, once.

        The legacy answer is the active ``.pln`` path as a string; the MSFS
        2024 answer is a :class:`MsfsPlannedRoute`. "" is a real legacy answer
        -- no active plan; None is no answer yet (or one already taken).
        """
        if self._flight_plan_modern:
            wasm = getattr(self, "_wasm_bridge", None)
            packet = None
            if wasm is not None:
                try:
                    packet = wasm.planned_route_reply()
                except Exception:
                    log.debug("the planned-route reply raised", exc_info=True)
            fallback = False
            if packet is not None:
                from .msfs_planned_route import parse_packet

                parsed = parse_packet(packet)
                if parsed is not None:
                    self._flight_plan_modern = False
                    self._flight_plan_legacy_sent = False
                    return parsed
                # A malformed packet is no reason to lose the plan entirely.
                fallback = True
            elif time.monotonic() - self._flight_plan_modern_at \
                    >= self._PLANNED_ROUTE_PROBE_S:
                fallback = True
            if not fallback:
                return None
            if not self._flight_plan_legacy_sent:
                self._flight_plan_legacy_sent = \
                    self._request_legacy_flight_plan()
            with self._system_state_lock:
                answer = self._system_state.pop(
                    self._FLIGHT_PLAN_REQUEST_ID, None)
            if answer is not None:
                self._flight_plan_modern = False
                self._flight_plan_legacy_sent = False
                return answer
            return None
        with self._system_state_lock:
            return self._system_state.pop(self._FLIGHT_PLAN_REQUEST_ID, None)

    def load_fms_plan(self, route) -> bool:
        """The route into the simulator's own flight plan.

        ``SimConnect_FlightPlanLoad`` takes a file path rather than a
        buffer, so the route is written to a temp ``.pln`` and the path
        handed over. The call is fire-and-forget -- the SDK documents
        it as "no error, no response" -- and what the simulator made of
        it comes back the usual way: the next ``FlightPlan`` system
        state names this file, and the waypoint-synced avionics (the
        stock Garmin units among them) draw it. An FMS that keeps its
        own route model does not follow, which no external call can
        change.
        """
        sim = self._sim
        if not self._connected or sim is None:
            return False
        try:
            from ..atc.route import to_pln

            text = to_pln(route)
        except Exception:
            log.debug("the .pln text could not be built", exc_info=True)
            return False
        if not text:
            return False
        import os
        import tempfile

        path = os.path.join(tempfile.gettempdir(), "meridianatc_plan.pln")
        try:
            with open(path, "w", encoding="utf-8") as f:
                f.write(text)
        except OSError:
            log.debug("the .pln could not be written", exc_info=True)
            return False
        try:
            hr = sim.dll.FlightPlanLoad(
                sim.hSimConnect, os.fsencode(os.path.abspath(path)))
        except Exception:
            log.debug("FlightPlanLoad raised", exc_info=True)
            return False
        if sim.IsHR(hr, 0):
            # The readback names this file the active plan: it is the
            # echo of this write, not a pilot's load, and the engine
            # must not re-adopt (and reset the flight over) it.
            self._pln_uploaded = os.path.abspath(path)
            return True
        return False

    # ------------------------------------------------------------------
    # fuel
    # ------------------------------------------------------------------

    # The legacy [FUEL]-section tanks, paired (capacity, quantity), in the
    # order a real fueller would service them: centre first, then the
    # mains, then the auxiliaries. Capacities and quantities are in the
    # wrapper's own request table, so they read through ``_get`` by name.
    _LEGACY_TANKS: tuple[tuple[str, str], ...] = (
        ("FUEL_TANK_CENTER_CAPACITY", "FUEL_TANK_CENTER_QUANTITY"),
        ("FUEL_TANK_LEFT_MAIN_CAPACITY", "FUEL_TANK_LEFT_MAIN_QUANTITY"),
        ("FUEL_TANK_RIGHT_MAIN_CAPACITY", "FUEL_TANK_RIGHT_MAIN_QUANTITY"),
        ("FUEL_TANK_CENTER2_CAPACITY", "FUEL_TANK_CENTER2_QUANTITY"),
        ("FUEL_TANK_CENTER3_CAPACITY", "FUEL_TANK_CENTER3_QUANTITY"),
        ("FUEL_TANK_LEFT_AUX_CAPACITY", "FUEL_TANK_LEFT_AUX_QUANTITY"),
        ("FUEL_TANK_RIGHT_AUX_CAPACITY", "FUEL_TANK_RIGHT_AUX_QUANTITY"),
        ("FUEL_TANK_LEFT_TIP_CAPACITY", "FUEL_TANK_LEFT_TIP_QUANTITY"),
        ("FUEL_TANK_RIGHT_TIP_CAPACITY", "FUEL_TANK_RIGHT_TIP_QUANTITY"),
        ("FUEL_TANK_EXTERNAL1_CAPACITY", "FUEL_TANK_EXTERNAL1_QUANTITY"),
        ("FUEL_TANK_EXTERNAL2_CAPACITY", "FUEL_TANK_EXTERNAL2_QUANTITY"),
    )

    def fuel_tanks(self) -> list[tuple[str, float, float]]:
        """(variable name, capacity, quantity) per tank, in gallons.

        Which names is the model's: a 2024 [FUEL_SYSTEM] aircraft has its
        tanks under ``FUELSYSTEM TANK <index>``, a legacy one under
        ``FUEL TANK <name>``. Capacity may come back 0 on a model that
        reports the quantity alone; the tank still counts, because a
        capacity of 0 is a model that does not publish it, not a tank
        that holds nothing.
        """
        if not self._connected:
            return []
        tanks: list[tuple[str, float, float]] = []
        if bool(self._values.get("new_fuel_system")):
            count = self._get("FUELSYSTEM_TANK_COUNT") or 0
            for index in range(1, max(1, int(count)) + 1):
                cap = self._get(f"FUELSYSTEM_TANK_CAPACITY:{index}")
                qty = self._get(f"FUELSYSTEM_TANK_QUANTITY:{index}")
                if cap is None and qty is None:
                    continue
                tanks.append((f"FUELSYSTEM TANK QUANTITY:{index}",
                              float(cap or 0.0), float(qty or 0.0)))
            if tanks:
                return tanks
        for cap_name, qty_name in self._LEGACY_TANKS:
            cap = self._get(cap_name)
            qty = self._get(qty_name)
            if cap is None and qty is None:
                continue
            tanks.append((_simvar_name(qty_name),
                          float(cap or 0.0), float(qty or 0.0)))
        return tanks

    def set_fuel(self, gallons: float) -> bool:
        """Put *gallons* of fuel aboard, spread over the tanks it has.

        The turnaround's fallback where GSX cannot be asked: each tank is
        written in its own scheme (``FUELSYSTEM TANK`` on a [FUEL_SYSTEM]
        model, ``FUEL TANK`` on a legacy one), centre tanks first as a
        fueller would, and never past a capacity the model declares. A
        write that the simulator refuses is answered False, not retried --
        the caller falls back to asking GSX.
        """
        if not self._connected:
            return False
        try:
            gallons = float(gallons)
        except (TypeError, ValueError):
            return False
        if not math.isfinite(gallons) or gallons < 0.0:
            return False
        tanks = self.fuel_tanks()
        if not tanks:
            # A model that publishes no tanks may still take the total.
            return self.set_variable("FUEL TOTAL QUANTITY", float(gallons),
                                     unit="Gallons")
        remaining = max(0.0, float(gallons))
        total_cap = sum(cap for _n, cap, _q in tanks)
        if total_cap > 0.0:
            remaining = min(remaining, total_cap)
        wrote = False
        for name, cap, _qty in tanks:
            fill = min(remaining, cap) if cap > 0.0 else remaining
            # Every tank gets a target, including zero: stopping at the
            # first filled tank would leave the trailing tanks' old fuel
            # aboard and the total would not be what was asked for.
            if self.set_variable(name, fill, unit="Gallons"):
                remaining -= fill
                wrote = True
            remaining = max(0.0, remaining)
        return wrote

    def close(self) -> None:
        self._connected = False
        sim = self._sim
        hook = self._batch_hook
        if hook is not None:
            if sim is not None:
                with contextlib.suppress(Exception):
                    from ..integrations.aitraffic import remove_dispatch

                    remove_dispatch(sim, hook)
            self._batch_hook = None
        batch_lock = getattr(self, "_batch_lock", None)
        with batch_lock if batch_lock is not None else contextlib.nullcontext():
            self._batch_names = ()
            self._batch_set = frozenset()
            self._batch_raw = {}
            self._batch_at = 0.0
            self._batch_fails = 0
            self._batch_def_id = None
            self._batch_req_id = None
            self._batch_send_names.clear()
            self._early_batch_refused.clear()
        state_lock = getattr(self, "_state_lock", None)
        with state_lock if state_lock is not None else contextlib.nullcontext():
            self._events.clear()
            self._dead_events.clear()
            self._event_send_names.clear()
            self._writers.clear()
            self._write_send_names.clear()
            self._unwritable.clear()
            pending = getattr(self, "_pending_pushback_refusals", None)
            if pending is not None:
                pending.clear()
        self._freq_event_style.clear()
        with self._system_state_lock:
            self._system_state.clear()
        for bridge_attr in ("_wasm_bridge", "_input_event_bridge"):
            bridge = getattr(self, bridge_attr, None)
            if bridge is not None:
                with contextlib.suppress(Exception):
                    bridge.close()
                setattr(self, bridge_attr, None)
        if sim is not None:
            with contextlib.suppress(Exception):
                sim.exit()
            self._sim = None
            self._requests = None


# What an aeroplane calls itself, from what the simulator reports about it.
#
# The tables moved to :mod:`meridianatc.atc.speech`, next to the telephony names
# they are the inverse of, because the user's aeroplane was not the only thing
# that needed them: every other aeroplane in the simulator was spelling its
# registration on the radio for want of exactly this.
def _radio_callsign(registration: str, airline: str, number: str,
                    aircraft_type: str = "") -> str:
    from ..atc.speech import radio_callsign

    return radio_callsign(registration, airline, number, aircraft_type)



# --------------------------------------------------------------------------
# offline sources
# --------------------------------------------------------------------------


@serialized_methods(
    "set_com", "swap_com", "set_nav", "set_adf", "set_squawk", "pushback",
    "loaded_flight_plan", "request_flight_plan", "flight_plan_reply",
    "load_fms_plan", "fuel_tanks", "close")
class _ScriptedSource:
    """The radio, plan and fuel surface shared by offline state sources.

    A manual or replay source is flown by the same controller and the same
    first officer as a simulator source, so nothing above a source may have
    to ask which kind it is holding before it tunes a radio.
    """

    def set_com(self, mhz: float, radio: int = 1, standby: bool = False) -> bool:
        try:
            value = round(float(mhz), 3)
        except (TypeError, ValueError):
            return False
        if not (118.0 <= value <= 136.999):
            return False
        field_name = f"com{int(radio)}_{'standby' if standby else 'active'}"
        if not hasattr(self._state, field_name):
            return False
        setattr(self._state, field_name, value)
        return True

    def swap_com(self, radio: int = 1) -> bool:
        active = f"com{int(radio)}_active"
        standby = f"com{int(radio)}_standby"
        if not hasattr(self._state, active):
            return False
        was = getattr(self._state, active)
        setattr(self._state, active, getattr(self._state, standby))
        setattr(self._state, standby, was)
        return True

    def set_nav(self, mhz: float, radio: int = 1) -> bool:
        """Tune the scripted aeroplane's NAV1, as the simulator would."""
        try:
            value = round(float(mhz), 3)
        except (TypeError, ValueError):
            return False
        if int(radio) != 1 or not (108.0 <= value <= 117.95):
            return False
        self._state.nav1_freq = value
        return True

    def set_adf(self, khz: float, radio: int = 1) -> bool:
        """Tune the scripted aeroplane's ADF1 for an NDB approach."""
        try:
            value = round(float(khz), 3)
        except (TypeError, ValueError):
            return False
        if int(radio) != 1 or not (190.0 <= value <= 1750.0):
            return False
        self._state.adf1_freq_khz = value
        return True

    def set_squawk(self, code: str) -> bool:
        text = "".join(c for c in str(code) if c.isdigit())[:4]
        if len(text) != 4 or any(c not in "01234567" for c in text):
            return False
        self._state.transponder_code = text
        return True

    def pushback(self) -> bool:
        """No simulator, so no tug. Answered rather than raised, so that a
        controller working without one still finishes its sentence."""
        return False

    def loaded_flight_plan(self) -> str | None:
        """No simulator, so no plan it could be holding. None, not ""."""
        return None

    def request_flight_plan(self) -> bool:
        """Nothing to ask; there is no simulator to hold a plan."""
        return False

    def flight_plan_reply(self) -> str | None:
        return None

    def load_fms_plan(self, route) -> bool:
        """No simulator to load it into."""
        return False

    def fuel_tanks(self) -> list:
        return []

    def close(self) -> None:
        return None


@serialized_methods(
    "connect", "read", "update", "set_fuel")
class ManualSource(_ScriptedSource):
    """A state the operator sets directly, for use without a simulator.

    Everything in the ATC stack -- frequency resolution, phraseology, voices,
    ATIS -- can be exercised through this, which is what makes the system
    testable and demonstrable on a machine with no sim installed.
    """

    def __init__(self, state: AircraftState | None = None):
        self._io_lock = threading.RLock()
        self._state = state or AircraftState(connected=True, source="manual")
        self._state.connected = True
        self._state.source = "manual"

    @property
    def connected(self) -> bool:
        return True

    def connect(self) -> bool:
        return True

    def read(self) -> AircraftState:
        self._state.timestamp = time.monotonic()
        # A copy, not the live object. The engine compares the previous read
        # with the current one to spot a takeoff or a landing, and handing back
        # the same mutable instance makes every comparison see itself and no
        # transition ever fire.
        return replace(self._state)

    def update(self, **fields) -> AircraftState:
        for key, value in fields.items():
            if not hasattr(self._state, key):
                raise AttributeError(f"AircraftState has no field {key!r}")
            current = getattr(self._state, key)
            if isinstance(value, str):
                # A hand-typed token that merged ("270/where") would land as
                # a string in a numeric field and take the whole read path
                # down -- arithmetic and format failures everywhere the
                # value is used. Coerce to what the field already holds, or
                # refuse, rather than storing garbage.
                if isinstance(current, bool):
                    low = value.lower()
                    if low not in ("true", "yes", "on", "false", "no", "off"):
                        raise ValueError(
                            f"{key} is a switch; got {value!r}")
                    value = low in ("true", "yes", "on")
                elif isinstance(current, int):
                    value = int(float(value))
                elif isinstance(current, float):
                    value = float(value)
            setattr(self._state, key, value)
        return self._state

    def set_fuel(self, gallons: float) -> bool:
        """Refuel the aeroplane the scripted state is flying."""
        try:
            value = max(0.0, float(gallons))
            if self._state.fuel_capacity_gal > 0:
                value = min(value, self._state.fuel_capacity_gal)
            self._state.fuel_total_gal = value
            self._state.fuel_total_lb = value * 6.0
            return True
        except Exception:
            return False


@dataclass
class ReplayFrame:
    at_s: float
    fields: dict


@serialized_methods("connect", "read", "set_fuel")
class ReplaySource(_ScriptedSource):
    """Plays a scripted sequence of state changes against a wall clock."""

    def __init__(self, frames: Iterable[ReplayFrame], loop: bool = False,
                 speed: float = 1.0):
        self._io_lock = threading.RLock()
        self.frames = sorted(frames, key=lambda f: f.at_s)
        self.loop = loop
        self.speed = max(0.01, speed)
        self._state = AircraftState(connected=True, source="replay")
        self._started = time.monotonic()
        self._index = 0

    @property
    def connected(self) -> bool:
        return True

    def connect(self) -> bool:
        self._started = time.monotonic()
        self._index = 0
        return True

    def read(self) -> AircraftState:
        elapsed = (time.monotonic() - self._started) * self.speed
        while self._index < len(self.frames) and self.frames[self._index].at_s <= elapsed:
            for key, value in self.frames[self._index].fields.items():
                if hasattr(self._state, key):
                    setattr(self._state, key, value)
            self._index += 1
        if self.loop and self._index >= len(self.frames) and self.frames:
            self._started = time.monotonic()
            self._index = 0
        self._state.timestamp = time.monotonic()
        return replace(self._state)

    # The fuel and plan calls a real source answers; a replay is what it
    # is, so these are polite no-ops rather than missing methods.
    def set_fuel(self, gallons: float) -> bool:
        return False


def open_source(prefer_sim: bool = True, poll_interval: float = 0.25,
                simulator: str = "auto", xplane_host: str = "127.0.0.1",
                xplane_port: int = 49000, xplane_web_port: int = 8086,
                dll_path: str = ""):
    """Connect to the simulator if it is running, otherwise fall back."""
    if prefer_sim:
        from .xplane import XPlaneSource
        from .xpweb import XPlaneWebSource

        factories = []
        if simulator in ("auto", "msfs"):
            factories.append(lambda: SimConnectSource(poll_interval=poll_interval,
                                                       dll_path=dll_path))
        if simulator in ("auto", "xplane"):
            # UDP is preferred because it is the complete built-in aircraft
            # link (telemetry, control, radar and FMS upload). The 12.1.1+
            # Web API is the modern fallback when that UDP input is blocked;
            # it preserves telemetry and controls but honestly has no radar.
            factories.append(lambda: XPlaneSource(host=xplane_host, port=xplane_port,
                                                   web_port=xplane_web_port,
                                                   poll_interval=poll_interval))
            factories.append(lambda: XPlaneWebSource(host=xplane_host, port=xplane_port,
                                                      web_port=xplane_web_port,
                                                      poll_interval=poll_interval))
        for factory in factories:
            source = None
            try:
                source = factory()
                if source.connect():
                    return source
            except Exception:
                log.debug("simulator connection failed", exc_info=True)
            if source is not None:
                try:
                    source.close()
                except Exception:
                    log.debug("failed simulator connection cleanup", exc_info=True)
    return ManualSource()
