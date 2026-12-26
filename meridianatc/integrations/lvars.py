"""Reading a local variable out of the simulator, and writing one back.

Local variables -- the ``L:`` namespace -- are how add-ons like GSX publish
what they are doing. Since MSFS 2020 SU12 (and throughout MSFS 2024) plain
SimConnect reads them: ``SimConnect_AddToDataDefinition`` accepts a datum
named ``L:NAME`` in an ordinary definition, and the value arrives like any
other simulation variable. That is :class:`DirectBridge`, and on any
up-to-date simulator it needs nothing installed at all.

Two other ways remain for where direct definitions cannot reach -- an older
simulator, or an add-on that wants its own channel:

*The MobiFlight WASM module.* A small add-on many people already have for
hardware panels. It exposes a SimConnect *client data* channel: you write the
name of a variable into a command area and it writes the value into a data
area. :class:`MobiFlightBridge` speaks that protocol.

*Anything, through a file.* :class:`FileBridge` reads a small JSON object of
name to number, refreshed as often as whatever writes it likes. It exists
because it cannot fail in an interesting way, and because it lets somebody with
FSUIPC, a Lua script or a bespoke gauge feed this program in five lines.

All are optional and all fail quietly. A bridge that cannot connect reports
that it has nothing, and the caller carries on with what the aeroplane itself
says.

Writing is the same channel in the other direction, and the direct bridge
has it too: a definition bound to ``L:NAME`` is set with
``SimConnect_SetDataOnSimObject``. So does MobiFlight -- the module takes a
line of the simulator's own calculator code, so setting a variable is
``1 (>L:NAME)`` handed over as a command. A file cannot do it --
this program reads that file and does not own it -- so :attr:`Bridge.can_write`
exists to be asked rather than discovered by a write that quietly does
nothing. It is what lets :mod:`meridianatc.integrations.gsx` ask for a service
through GSX's own menu where it can, and fall back to the simulator's
pushback where it cannot.

What the module actually sends back
-----------------------------------

This used to be written as though registering a variable were enough, and it
is not: the values arrive as *messages*, and nothing was reading them. The
symptom was the worst kind -- a bridge that connected, reported itself
available, and answered every read with zero, which is indistinguishable from
a stand where nothing is happening. Three things were wrong and all three had
to be right before a single value could arrive.

*Somebody has to pump the messages.* Client data is delivered on the dispatch
queue like everything else in SimConnect. This opens its own connection and
runs its own pump, rather than borrowing the one flying the aeroplane: the
wrapper that owns that one does not know what a client data message is and
drops it, and a slow answer here must not stall the situation loop.

*The values are floats, not doubles, and one definition each.* The module
writes each variable as a four-byte float at its own offset, and a client that
declares one eight-byte block reads the first two variables as one number and
everything after it as rubbish.

*Two clients must not share a channel.* The module lets a client ask for its
own set of areas by name, and this asks. Without that, two programs reading
local variables at once overwrite each other's list of them -- and what that
looks like from here is variables that read zero for no reason.
"""

from __future__ import annotations

import contextlib
import ctypes
import ctypes.wintypes as w
import json
import logging
import struct
import threading
import time
from pathlib import Path

log = logging.getLogger(__name__)


class Bridge:
    """Somewhere local variables can be read from."""

    name = "none"
    #: Why there is nothing here, in words, when a way in was tried and
    #: failed. "GSX does nothing" has four causes and only one of them is
    #: the module everybody is told to install, so the diagnostic says which
    #: rather than always naming the commonest.
    trouble = ""

    @property
    def available(self) -> bool:
        return False

    @property
    def can_write(self) -> bool:
        """Whether :meth:`write` does anything. Asked before it is used."""
        return False

    def read(self, names) -> dict:
        """The current value of each name, as far as it is known."""
        return {}

    def write(self, name: str, value: float) -> bool:
        """Set one local variable. False when this bridge cannot."""
        return False

    def close(self) -> None:
        pass


class FileBridge(Bridge):
    """Local variables from a JSON file somebody else keeps up to date.

    The file is a flat object, and anything that can write one can drive this::

        {"FSDT_GSX_DEPARTURE_STATE": 4, "FSDT_GSX_BOARDING_STATE": 5}

    It is re-read when its modification time changes, so writing it every
    second costs nothing here.

    One-way. Whatever keeps the file is the thing talking to the simulator;
    writing a number into somebody else's file would reach nothing, so
    :attr:`can_write` stays false and the caller uses another way.
    """

    name = "file"

    def __init__(self, path: str | Path):
        self.path = Path(path)
        self._stamp = 0.0
        self._values: dict[str, float] = {}

    @property
    def available(self) -> bool:
        return self.path.exists()

    def read(self, names=None) -> dict:
        try:
            stamp = self.path.stat().st_mtime
        except OSError:
            return {}
        if stamp != self._stamp:
            try:
                loaded = json.loads(self.path.read_text(encoding="utf-8"))
            except Exception:
                log.debug("could not read %s", self.path, exc_info=True)
                return self._values
            self._stamp = stamp
            if isinstance(loaded, dict):
                self._values = {
                    str(k): float(v) for k, v in loaded.items()
                    if isinstance(v, (int, float))
                }
        if names is None:
            return dict(self._values)
        return {n: self._values[n] for n in names if n in self._values}


# --------------------------------------------------------------------------
# the MobiFlight WASM module
# --------------------------------------------------------------------------
#
# The protocol is three SimConnect client data areas with fixed names. The
# client writes a command string into one, the module answers in another, and
# the value of each registered variable arrives in the third as a four-byte
# float at the offset it was registered at.

MF_COMMAND = "MobiFlight.Command"
MF_RESPONSE = "MobiFlight.Response"
MF_LVARS = "MobiFlight.LVars"

MESSAGE_SIZE = 1024
MAX_VARS = 290                      # what the module allocates room for
VALUE_SIZE = 4                      # a float, which is what the module writes
NUL = b"\x00"                       # what a string in a fixed-width area ends at

# Our own ids. They only have to be unique inside this client, and the second
# set is for the channel the module makes when a client asks for one of its
# own.
_AREA_COMMAND, _AREA_RESPONSE, _AREA_LVARS = 1971, 1972, 1973
_AREA_MINE = 1981                   # +0 command, +1 response, +2 lvars
_DEF_COMMAND, _DEF_RESPONSE = 1971, 1972
_DEF_LVAR_BASE = 2000               # one definition per variable, plus index
_REQ_RESPONSE = 1971
_REQ_LVAR_BASE = 2000               # likewise, so a message names its variable
# A second set, for the private channel. Not the same numbers: adding to a
# definition that already exists makes it longer rather than replacing it, so
# a channel claimed twice under one id describes a block of two thousand
# bytes and every message against it is then the wrong shape.
_DEF_COMMAND_MINE, _DEF_RESPONSE_MINE = 1981, 1982
_REQ_RESPONSE_MINE = 1982

# How far into a client data message the payload starts: the three words of
# the header and the seven the message itself carries.
_PAYLOAD_AT = 40

SIMCONNECT_CLIENTDATA_PERIOD_ON_SET = 3
SIMCONNECT_CLIENT_DATA_REQUEST_FLAG_CHANGED = 1

# The messages we care about, from the SDK header.
_RECV_EXCEPTION = 1
_RECV_QUIT = 3
_RECV_CLIENT_DATA = 16
_RECV_ENUMERATE_INPUT_EVENTS = 34
_RECV_GET_INPUT_EVENT = 35
_RECV_SUBSCRIBE_INPUT_EVENT = 36
_IE_DESCRIPTOR_STRUCT = struct.Struct("<64sQI")
_IE_LIST_HDR_STRUCT = struct.Struct("<IIII")  # req_id, array_size, entry_number, out_of
_IE_GET_HDR_STRUCT = struct.Struct("<II")       # req_id, eType
_IE_SUB_HDR_STRUCT = struct.Struct("<QI")       # hash, eType
_WASM_TEXT_SIZE = MESSAGE_SIZE - 4

# Where a SimConnect library is usually found. The one bundled with the Python
# wrapper is enough for this -- client data has been in SimConnect since FSX,
# unlike the facility API -- so it is tried as well as the SDK's.
_SEARCH: tuple[str, ...] = (
    r"C:\MSFS 2024 SDK\SimConnect SDK\lib\SimConnect.dll",
    r"C:\MSFS SDK\SimConnect SDK\lib\SimConnect.dll",
    r"C:\MSFS2024 SDK\SimConnect SDK\lib\SimConnect.dll",
    r"C:\Program Files\MSFS SDK\SimConnect SDK\lib\SimConnect.dll",
)

# The call that decides whether a library is any use here.
_NEEDS = "SimConnect_MapClientDataNameToID"


class _Recv(ctypes.Structure):
    """The header on the front of every message the simulator sends."""

    _fields_ = [("dwSize", w.DWORD), ("dwVersion", w.DWORD),
                ("dwID", w.DWORD)]


class _ClientData(_Recv):
    """SIMCONNECT_RECV_CLIENT_DATA, with the payload spelled out.

    The declaration ends where the C one says ``dwData``. What follows is
    whatever the definition this message answers asked for: four bytes for a
    variable's value, a whole message buffer for a response string.
    """

    _pack_ = 1
    _fields_ = [
        ("dwRequestID", w.DWORD),
        ("dwObjectID", w.DWORD),
        ("dwDefineID", w.DWORD),
        ("dwFlags", w.DWORD),
        ("dwentrynumber", w.DWORD),
        ("dwoutof", w.DWORD),
        ("dwDefineCount", w.DWORD),
        ("data", ctypes.c_ubyte * MESSAGE_SIZE),
    ]


def find_simconnect(extra: str = "") -> Path | None:
    """A SimConnect library that can carry client data, if there is one.

    Reuses dynamic SDK/Steam/Xbox discovery from :mod:`facilities`, then
    falls back to the wrapper's bundled SimConnect.dll.
    """
    import os

    from .facilities import find_simconnect as _find_modern

    modern = _find_modern(extra)
    if modern is not None:
        return modern

    candidates = [extra] if extra else []
    candidates += list(_SEARCH)
    try:
        import SimConnect as _wrapper

        here = Path(_wrapper.__file__).parent
        candidates += [str(here / "SimConnect.dll"),
                       str(here / "SimConnectDLL" / "SimConnect.dll")]
    except Exception:
        pass

    seen = set()
    for candidate in candidates:
        if not candidate or candidate in seen:
            continue
        seen.add(candidate)
        path = Path(os.path.expandvars(candidate))
        if not path.is_file():
            continue
        try:
            library = ctypes.WinDLL(str(path))
            getattr(library, _NEEDS)
        except (OSError, AttributeError):
            continue
        return path
    return None


def _declare(dll) -> None:
    """Spell out the argument types of every call this uses.

    Not optional. ``fEpsilon`` is a float, and a float passed to an
    undeclared ctypes function on this platform goes in the wrong register --
    so the definition is built with an epsilon of whatever happened to be
    there, and a value that changes by less than it never arrives.
    """
    dll.SimConnect_Open.argtypes = [
        ctypes.POINTER(w.HANDLE), ctypes.c_char_p, w.HWND, w.DWORD,
        w.HANDLE, w.DWORD]
    dll.SimConnect_Close.argtypes = [w.HANDLE]
    dll.SimConnect_MapClientDataNameToID.argtypes = [
        w.HANDLE, ctypes.c_char_p, w.DWORD]
    dll.SimConnect_AddToClientDataDefinition.argtypes = [
        w.HANDLE, w.DWORD, w.DWORD, w.DWORD, ctypes.c_float, w.DWORD]
    dll.SimConnect_RequestClientData.argtypes = [
        w.HANDLE, w.DWORD, w.DWORD, w.DWORD, ctypes.c_int, w.DWORD,
        w.DWORD, w.DWORD, w.DWORD]
    dll.SimConnect_SetClientData.argtypes = [
        w.HANDLE, w.DWORD, w.DWORD, w.DWORD, w.DWORD, w.DWORD,
        ctypes.c_void_p]
    dll.SimConnect_GetNextDispatch.argtypes = [
        w.HANDLE, ctypes.POINTER(ctypes.POINTER(_Recv)),
        ctypes.POINTER(w.DWORD)]
    # The ordinary data path, which is how L: variables are read and written
    # directly since SU12 -- no module involved.
    dll.SimConnect_AddToDataDefinition.argtypes = [
        w.HANDLE, w.DWORD, ctypes.c_char_p, ctypes.c_char_p, w.DWORD,
        ctypes.c_float, w.DWORD]
    dll.SimConnect_RequestDataOnSimObject.argtypes = [
        w.HANDLE, w.DWORD, w.DWORD, w.DWORD, w.DWORD, w.DWORD, w.DWORD,
        w.DWORD, w.DWORD]
    dll.SimConnect_SetDataOnSimObject.argtypes = [
        w.HANDLE, w.DWORD, w.DWORD, w.DWORD, w.DWORD, w.DWORD,
        ctypes.c_void_p]


class MobiFlightBridge(Bridge):
    """Local variables through the MobiFlight WASM module.

    Everything here is best effort. The module may not be installed, may be a
    version that names its areas differently, or may simply not answer; in
    every one of those cases this reports itself unavailable and the caller
    uses something else. It never raises into the situation loop.
    """

    name = "MobiFlight"

    # How long the module is given to answer the request for a channel of our
    # own. It is a message round trip inside one machine; a second is already
    # generous, and failing it is not fatal -- the shared channel still works,
    # it is only shared.
    CLIENT_WAIT_S = 1.5
    # How often the pump looks for a message. Values arrive when they change,
    # and a tug is not a fast-moving thing.
    PUMP_S = 0.05

    def __init__(self, client: str = "MeridianATC", dll_path: str = "",
                 dll=None, handle=None):
        self.client = "".join(c for c in (client or "MeridianATC")
                              if c.isalnum() or c in "_-") or "MeridianATC"
        self.dll_path = dll_path
        self._dll = dll
        self._handle = handle
        self._own_connection = dll is None
        self._ready = False
        self._failed = False
        self.trouble = ""
        self._stop = threading.Event()
        self._pump: threading.Thread | None = None
        self._lock = threading.Lock()
        self._dispatch_lock = threading.Lock()
        # The variables asked for, in the order they were asked for, which is
        # the order the module writes them in. Slots are monotonic so an
        # individual failure never shifts another variable's index.
        self._registered: list[str] = []
        self._subscribed: set[str] = set()
        self._added: set[str] = set()
        self._values: dict[str, float] = {}
        # Which set of areas is in use: ours if the module gave us one, and
        # the shared one otherwise.
        self._area_command = _AREA_COMMAND
        self._area_lvars = _AREA_LVARS
        self._def_command = _DEF_COMMAND
        self._answers: list[str] = []

    # -- setting up ---------------------------------------------------

    def open(self) -> bool:
        """Connect, claim the areas, and ask for a channel of our own."""
        if self._ready:
            return True
        if self._failed:
            return False
        try:
            if self._own_connection:
                found = find_simconnect(self.dll_path)
                if found is None:
                    log.info("no SimConnect library for the local variables")
                    self.trouble = "no SimConnect library was found"
                    self._failed = True
                    return False
                self._dll = ctypes.WinDLL(str(found))
                _declare(self._dll)
                handle = w.HANDLE()
                if self._dll.SimConnect_Open(
                        ctypes.byref(handle),
                        f"MeridianATC {self.client}".encode("ascii", "ignore"),
                        None, 0, None, 0) != 0:
                    # The commonest answer by a mile, and it is not a fault:
                    # there is nothing to connect to yet.
                    self.trouble = "the simulator is not running"
                    self._failed = True
                    return False
                self._handle = handle
            if not self._claim(MF_COMMAND, MF_RESPONSE, MF_LVARS,
                               _AREA_COMMAND, _AREA_RESPONSE, _AREA_LVARS):
                self.trouble = ("the simulator would not open a client data "
                                "channel")
                self._shut()
                self._failed = True
                return False
        except Exception as exc:
            log.info("the MobiFlight bridge could not start", exc_info=True)
            self.trouble = f"the channel could not be opened ({exc})"
            self._shut()
            self._failed = True
            return False

        self._ready = True
        self._start_pump()
        self._ask_for_a_channel()
        return True

    def connect(self, simconnect_handle=None, dll=None) -> bool:
        """Kept for the caller that used to hand over the flying session.

        The session is no longer borrowed -- see the module docstring -- so
        both arguments are ignored and this is :meth:`open` by another name.
        """
        return self.open()

    def _claim(self, command: str, response: str, lvars: str,
               area_command: int, area_response: int, area_lvars: int,
               def_command: int = _DEF_COMMAND,
               def_response: int = _DEF_RESPONSE,
               req_response: int = _REQ_RESPONSE) -> bool:
        """Map one set of three areas, and subscribe to the answers."""
        dll, handle = self._dll, self._handle
        ok = 0
        for name, area in ((command, area_command), (response, area_response),
                           (lvars, area_lvars)):
            ok |= dll.SimConnect_MapClientDataNameToID(
                handle, name.encode("ascii"), area)
        # The command and the response are one message-sized block each.
        ok |= dll.SimConnect_AddToClientDataDefinition(
            handle, def_command, 0, MESSAGE_SIZE, 0.0, 0)
        ok |= dll.SimConnect_AddToClientDataDefinition(
            handle, def_response, 0, MESSAGE_SIZE, 0.0, 0)
        if ok != 0:
            log.debug("SimConnect refused a client data call (%s)", ok)
            return False
        # Hear what the module says back. Without this the handshake below
        # can only ever time out.
        try:
            if dll.SimConnect_RequestClientData(
                    handle, area_response, req_response, def_response,
                    SIMCONNECT_CLIENTDATA_PERIOD_ON_SET, 0, 0, 0, 0) != 0:
                return False
        except Exception:
            log.debug("could not subscribe to the module's answers",
                      exc_info=True)
            return False
        self._area_command = area_command
        self._area_lvars = area_lvars
        self._def_command = def_command
        return True

    def _ask_for_a_channel(self) -> None:
        """Ask the module for a set of areas nobody else is writing to.

        Where the module is old enough not to answer, the shared channel is
        kept: sharing it works, it is only fragile if something else is doing
        the same thing at the same time.
        """
        with self._lock:
            self._answers.clear()
        if not self._send(f"MF.Clients.Add.{self.client}"):
            return
        wanted = f"{self.client}.Finished"
        deadline = time.monotonic() + self.CLIENT_WAIT_S
        while time.monotonic() < deadline:
            with self._lock:
                found = any(wanted in answer for answer in self._answers)
            if found:
                break
            time.sleep(self.PUMP_S)
        else:
            log.info("the MobiFlight module kept us on the shared channel")
            return
        if self._claim(f"{self.client}.Command", f"{self.client}.Response",
                       f"{self.client}.LVars",
                       _AREA_MINE, _AREA_MINE + 1, _AREA_MINE + 2,
                       _DEF_COMMAND_MINE, _DEF_RESPONSE_MINE,
                       _REQ_RESPONSE_MINE):
            log.info("MobiFlight gave us our own channel")

    @property
    def available(self) -> bool:
        return self._ready and not self._failed

    # -- the pump -----------------------------------------------------

    def _start_pump(self) -> None:
        if self._pump is not None:
            return
        self._stop.clear()
        self._pump = threading.Thread(target=self._run, name="lvars",
                                      daemon=True)
        self._pump.start()

    def _run(self) -> None:
        while not self._stop.is_set():
            try:
                while self.pump_once():
                    pass
            except Exception:
                log.debug("the local variable pump raised", exc_info=True)
            self._stop.wait(self.PUMP_S)

    def pump_once(self) -> bool:
        """Take one message off the queue. True if there was one.

        Public because it is the whole of what a test needs to drive: a fake
        library that hands back one message and a bridge that turns it into a
        number is the entire contract with the module.
        """
        if self._dll is None or self._handle is None:
            return False
        data = ctypes.POINTER(_Recv)()
        size = w.DWORD()
        with self._dispatch_lock:
            if self._dll is None or self._handle is None:
                return False
            if self._dll.SimConnect_GetNextDispatch(
                    self._handle, ctypes.byref(data), ctypes.byref(size)) != 0:
                return False
            if not data:
                return False
            which = data.contents.dwID
            if which == _RECV_CLIENT_DATA:
                self._heard(ctypes.cast(data,
                                        ctypes.POINTER(_ClientData)).contents)
            elif which == _RECV_QUIT:
                self._ready = False
            elif which == _RECV_EXCEPTION:
                log.debug("SimConnect refused something on the lvar channel")
            return True

    def _heard(self, message) -> None:
        """One client data message: a variable's value, or an answer.

        Never reads further into the message than the message goes. The
        structure declares a payload big enough for a whole command string,
        because the response area is that size -- but a four-byte value
        arrives in a message forty-four bytes long, and reading a kilobyte
        out of it would be reading somebody else's memory. So the header's
        own length is what bounds every read here.
        """
        carried = max(0, int(message.dwSize) - _PAYLOAD_AT)
        request = int(message.dwRequestID)
        if request in (_REQ_RESPONSE, _REQ_RESPONSE_MINE):
            raw = bytes(message.data[:min(carried, MESSAGE_SIZE)])
            answer = raw.split(NUL, 1)[0].decode("ascii", "ignore").strip()
            if answer:
                with self._lock:
                    self._answers.append(answer)
                    del self._answers[:-16]
            return
        if carried < VALUE_SIZE:
            return
        index = request - _REQ_LVAR_BASE
        value = struct.unpack("<f", bytes(message.data[:VALUE_SIZE]))[0]
        with self._lock:
            if not (0 <= index < len(self._registered)):
                return
            name = self._registered[index]
            if not name:
                return
            self._values[name] = float(value)

    # -- talking to it ------------------------------------------------

    def _send(self, command: str) -> bool:
        if self._dll is None or self._handle is None:
            return False
        buffer = ctypes.create_string_buffer(
            command.encode("ascii", "ignore")[:MESSAGE_SIZE - 1], MESSAGE_SIZE)
        try:
            result = self._dll.SimConnect_SetClientData(
                self._handle, self._area_command, self._def_command, 0, 0,
                MESSAGE_SIZE, ctypes.cast(buffer, ctypes.c_void_p))
            return result == 0
        except Exception:
            log.debug("could not send %r", command, exc_info=True)
            self._failed = True
            return False

    def register(self, names) -> bool:
        """Ask the module to publish these variables.

        Each gets its own definition, at its own offset, subscribed
        separately -- so a message says which variable it carries and a
        variable that never changes again keeps the last value it had.
        """
        if not self.open():
            return False
        wanted_names = list(dict.fromkeys(n for n in names if n))
        to_process: list[tuple[int, str]] = []
        with self._lock:
            registered_index = {n: i for i, n in enumerate(self._registered) if n}
            for name in wanted_names:
                idx = registered_index.get(name)
                if idx is not None:
                    if name not in self._added:
                        to_process.append((idx, name))
                    continue
                if len(self._registered) >= MAX_VARS:
                    continue
                idx = len(self._registered)
                self._registered.append(name)
                registered_index[name] = idx
                to_process.append((idx, name))
        if not to_process:
            return True

        dll, handle = self._dll, self._handle
        for offset, name in to_process:
            with self._lock:
                need_define = name not in self._subscribed
            if need_define:
                try:
                    if dll.SimConnect_AddToClientDataDefinition(
                            handle, _DEF_LVAR_BASE + offset, offset * VALUE_SIZE,
                            VALUE_SIZE, 0.0, 0) != 0:
                        raise OSError("the definition was refused")
                    dll.SimConnect_RequestClientData(
                        handle, self._area_lvars, _REQ_LVAR_BASE + offset,
                        _DEF_LVAR_BASE + offset,
                        SIMCONNECT_CLIENTDATA_PERIOD_ON_SET,
                        SIMCONNECT_CLIENT_DATA_REQUEST_FLAG_CHANGED, 0, 0, 0)
                except Exception:
                    log.debug("could not subscribe to %s", name, exc_info=True)
                    with self._lock:
                        # Tombstone in place so later slot indices never shift.
                        if name not in self._values:
                            self._registered[offset] = ""
                    self._failed = True
                    return False
                with self._lock:
                    self._subscribed.add(name)
            # The module is told last, so that the subscription is already in
            # place when the first value is written.
            if not self._send(f"MF.SimVars.Add.(L:{name})"):
                return False
            with self._lock:
                self._added.add(name)
        return True

    @property
    def can_write(self) -> bool:
        return self.available

    def write(self, name: str, value: float) -> bool:
        """Set a local variable, through the module's calculator code.

        The module has no "set variable" command. What it has is a command
        that runs a line of the simulator's own calculator code, and setting
        a variable is one of those -- ``1 (>L:FSDT_GSX_MENU_OPEN)``. An
        integral value is sent without its decimal point, because a GSX menu
        choice is an index and ``2.0`` is not one.
        """
        if not self.open():
            return False
        number = float(value)
        literal = str(int(number)) if number.is_integer() else repr(number)
        return self._send(f"MF.SimVars.Set.{literal} (>L:{name})")

    def read(self, names=None) -> dict:
        """Whatever the module has published, by name.

        Only the variables that have actually arrived. A name that was asked
        for and has never been sent is left out rather than reported as zero:
        the caller reads a missing name as "nothing known", and a zero as
        "GSX says there is nothing at this stand", and those are opposite
        answers.
        """
        if names:
            self.register(names)
        if not self.available:
            return {}
        with self._lock:
            found = dict(self._values)
        if names is not None:
            wanted = set(names)
            found = {n: v for n, v in found.items() if n in wanted}
        return found

    # -- shutting down ------------------------------------------------

    def _shut(self) -> None:
        if self._own_connection and self._dll is not None and self._handle:
            with contextlib.suppress(Exception):
                self._dll.SimConnect_Close(self._handle)
        self._handle = None

    def close(self) -> None:
        self._ready = False
        self._stop.set()
        pump, self._pump = self._pump, None
        if pump is not None and pump.is_alive():
            pump.join(timeout=1.0)
        self._shut()


# --------------------------------------------------------------------------
# plain SimConnect data definitions (SU12 and later, all of MSFS 2024)
# --------------------------------------------------------------------------
#
# A datum named "L:NAME" in an AddToDataDefinition call is a local variable.
# No module, no calculator code, no channel: the simulator answers a request
# with SIMCONNECT_RECV_SIMOBJECT_DATA like any other variable, and
# SetDataOnSimObject writes it. This is what the SDK documents at
# SimConnect_AddToDataDefinition, and it is the bridge to prefer wherever the
# simulator is new enough -- which is checked rather than assumed, because a
# definition a pre-SU12 simulator never heard of is refused with an
# exception, not a crash.

SIMCONNECT_OBJECT_ID_USER = 0
#: SIMCONNECT_RECV_ID_SIMOBJECT_DATA: the answer a data definition gets.
_RECV_SIMOBJECT_DATA = 8
#: SIMCONNECT_PERIOD_SECOND: a value a second is enough for a tug.
_PERIOD_SECOND = 4
#: SIMCONNECT_DATATYPE_FLOAT64: a double, the wrapper's default unit type.
_DATATYPE_FLOAT64 = 4
_REQUEST_DEFAULT = 0
_SET_DEFAULT = 0

# Our own ids, in a range apart from the MobiFlight ones above.
_DEF_LVAR_DIRECT = 4000
_REQ_LVAR_DIRECT = 4000
_DEF_LVAR_PROBE = 4999
_REQ_LVAR_PROBE = 4999

# How long open() gives the simulator to refuse the probe definition.
_PROBE_WAIT_S = 0.8


class DirectBridge(Bridge):
    """Local variables through ordinary SimConnect data definitions.

    The same contract as the module bridge -- :meth:`read` answers what is
    known, :meth:`write` sets a variable -- over the path every supported
    simulator already has. It is tried before MobiFlight on ``auto`` because
    it is strictly simpler: no add-on to install, no handshake, no shared
    channel two clients can collide on.
    """

    name = "simconnect"
    PUMP_S = 0.05

    def __init__(self, dll_path: str = "", dll=None, handle=None):
        self.dll_path = dll_path
        self._dll = dll
        self._handle = handle
        self._own_connection = dll is None
        self._ready = False
        self._failed = False
        self.trouble = ""
        self._stop = threading.Event()
        self._pump: threading.Thread | None = None
        self._lock = threading.Lock()
        self._dispatch_lock = threading.Lock()
        self._registered: list[str] = []
        self._values: dict[str, float] = {}
        # The probe's verdict: an exception during the probe window means the
        # simulator refused the L: definition and this bridge has nothing.
        # SIMCONNECT_RECV_EXCEPTION carries dwException, not dwRequestID --
        # there is no request id to match on, and the probe is the only
        # outstanding request in its window anyway.
        self._probing = False
        self._probe_refused = False
        self._probe_heard = False

    def open(self) -> bool:
        if self._ready:
            return True
        if self._failed:
            return False
        try:
            if self._own_connection:
                found = find_simconnect(self.dll_path)
                if found is None:
                    self.trouble = "no SimConnect library was found"
                    self._failed = True
                    return False
                self._dll = ctypes.WinDLL(str(found))
                _declare(self._dll)
                handle = w.HANDLE()
                if self._dll.SimConnect_Open(
                        ctypes.byref(handle), b"MeridianATC LVars",
                        None, 0, None, 0) != 0:
                    self.trouble = "the simulator is not running"
                    self._failed = True
                    return False
                self._handle = handle
            self._start_pump()
            if not self._probe():
                self.trouble = ("this simulator does not accept L: data "
                                "definitions")
                self._failed = True
                self.close()
                return False
        except Exception as exc:
            log.info("the direct lvar bridge could not start", exc_info=True)
            self.trouble = f"the channel could not be opened ({exc})"
            self.close()
            self._failed = True
            return False
        self._ready = True
        return True

    def _probe(self) -> bool:
        """Whether this simulator takes L: variables in a data definition.

        A pre-SU12 simulator refuses the definition with an exception
        message; a modern one either answers with data or simply keeps the
        request pending. So: ask for a name nothing else defines, and read
        the dispatch queue briefly for a refusal.
        """
        dll, handle = self._dll, self._handle
        if dll.SimConnect_AddToDataDefinition(
                handle, _DEF_LVAR_PROBE, b"L:MERIDIANATC_PROBE",
                b"number", _DATATYPE_FLOAT64, 0.0, 0) != 0:
            return False
        self._probing = True
        dll.SimConnect_RequestDataOnSimObject(
            handle, _REQ_LVAR_PROBE, _DEF_LVAR_PROBE,
            SIMCONNECT_OBJECT_ID_USER, _PERIOD_SECOND, _REQUEST_DEFAULT,
            0, 0, 0)
        deadline = time.monotonic() + _PROBE_WAIT_S
        while time.monotonic() < deadline and not self._probe_refused:
            time.sleep(self.PUMP_S)
        self._probing = False
        # Stop the probe's periodic request; it has done its job.
        with contextlib.suppress(Exception):
            dll.SimConnect_RequestDataOnSimObject(
                handle, _REQ_LVAR_PROBE, _DEF_LVAR_PROBE,
                SIMCONNECT_OBJECT_ID_USER, 0, _REQUEST_DEFAULT, 0, 0, 0)
        return not self._probe_refused

    @property
    def available(self) -> bool:
        return self._ready and not self._failed

    @property
    def can_write(self) -> bool:
        return self.available

    # -- the pump -----------------------------------------------------

    def _start_pump(self) -> None:
        if self._pump is not None:
            return
        self._stop.clear()
        self._pump = threading.Thread(target=self._run, name="lvars-direct",
                                      daemon=True)
        self._pump.start()

    def _run(self) -> None:
        while not self._stop.is_set():
            try:
                while self.pump_once():
                    pass
            except Exception:
                log.debug("the direct lvar pump raised", exc_info=True)
            self._stop.wait(self.PUMP_S)

    def pump_once(self) -> bool:
        if self._dll is None or self._handle is None:
            return False
        data = ctypes.POINTER(_Recv)()
        size = w.DWORD()
        with self._dispatch_lock:
            if self._dll is None or self._handle is None:
                return False
            if self._dll.SimConnect_GetNextDispatch(
                    self._handle, ctypes.byref(data), ctypes.byref(size)) != 0:
                return False
            if not data:
                return False
            which = data.contents.dwID
            if which == _RECV_SIMOBJECT_DATA:
                self._heard(ctypes.cast(data,
                                        ctypes.POINTER(_ClientData)).contents)
            elif which == _RECV_QUIT:
                self._ready = False
            elif which == _RECV_EXCEPTION:
                if self._probing:
                    self._probe_refused = True
                else:
                    log.debug("SimConnect refused a direct lvar request")
            return True

    def _heard(self, message) -> None:
        carried = max(0, int(message.dwSize) - _PAYLOAD_AT)
        if carried < 8:
            return
        request = int(message.dwRequestID)
        if request == _REQ_LVAR_PROBE:
            self._probe_heard = True
            return
        index = request - _REQ_LVAR_DIRECT
        value = struct.unpack("<d", bytes(message.data[:8]))[0]
        with self._lock:
            if not (0 <= index < len(self._registered)):
                return
            self._values[self._registered[index]] = float(value)

    # -- the contract --------------------------------------------------

    def register(self, names) -> bool:
        if not self.open():
            return False
        with self._lock:
            wanted = [n for n in names if n not in self._registered]
            start = len(self._registered)
            self._registered.extend(wanted)
        dll, handle = self._dll, self._handle
        for offset, name in enumerate(wanted, start=start):
            datum = f"L:{name}".encode("ascii", "ignore")
            try:
                if dll.SimConnect_AddToDataDefinition(
                        handle, _DEF_LVAR_DIRECT + offset, datum,
                        b"number", _DATATYPE_FLOAT64, 0.0, 0) != 0:
                    raise OSError("the definition was refused")
                if dll.SimConnect_RequestDataOnSimObject(
                        handle, _REQ_LVAR_DIRECT + offset,
                        _DEF_LVAR_DIRECT + offset, SIMCONNECT_OBJECT_ID_USER,
                        _PERIOD_SECOND, _REQUEST_DEFAULT, 0, 0, 0) != 0:
                    raise OSError("the data request was refused")
            except Exception:
                log.debug("could not subscribe to %s", name, exc_info=True)
                with self._lock:
                    for bad in wanted[offset - start:]:
                        if bad in self._registered and bad not in self._values:
                            self._registered.remove(bad)
                self._failed = True
                return False
        return True

    def read(self, names=None) -> dict:
        if names:
            self.register(names)
        if not self.available:
            return {}
        with self._lock:
            found = dict(self._values)
        if names is not None:
            wanted = set(names)
            found = {n: v for n, v in found.items() if n in wanted}
        return found

    def write(self, name: str, value: float) -> bool:
        """Set a local variable on the user object.

        The variable is defined first if it has not been, because
        ``SetDataOnSimObject`` writes the fields a definition declares --
        and the definition is also the probe that keeps this honest: a name
        the simulator refuses fails the call rather than writing into air.
        """
        if not self.open() or not self.register([name]):
            return False
        with self._lock:
            try:
                index = self._registered.index(name)
            except ValueError:
                return False
        payload = ctypes.c_double(float(value))
        try:
            return self._dll.SimConnect_SetDataOnSimObject(
                self._handle, _DEF_LVAR_DIRECT + index,
                SIMCONNECT_OBJECT_ID_USER, _SET_DEFAULT, 1, 8,
                ctypes.cast(ctypes.byref(payload), ctypes.c_void_p)) == 0
        except Exception:
            log.debug("could not set L:%s", name, exc_info=True)
            return False

    # -- shutting down -------------------------------------------------

    def _shut(self) -> None:
        if self._own_connection and self._dll is not None and self._handle:
            with contextlib.suppress(Exception):
                self._dll.SimConnect_Close(self._handle)
        self._handle = None

    def close(self) -> None:
        self._ready = False
        self._stop.set()
        pump, self._pump = self._pump, None
        if pump is not None and pump.is_alive():
            pump.join(timeout=1.0)
        self._shut()


class InputEventBridge(Bridge):
    """MSFS 2024 Input Events (``B:`` vars) via SimConnect_*InputEvent APIs.

    Modern MSFS 2024 aircraft expose switches, avionics, and autopilot controls
    as Input Events rather than legacy K-events or L-vars. Uses SimConnect's
    input-event API when exported by the loaded SimConnect.dll, and degrades
    gracefully on MSFS 2020 or older DLLs.
    """

    name = "input_events"
    PUMP_S = 0.05

    def __init__(self, dll_path: str = "", dll=None, handle=None):
        self.dll_path = dll_path
        self._dll = dll
        self._handle = handle
        self._own_connection = dll is None
        self._ready = False
        self._failed = False
        self.trouble = ""
        self._stop = threading.Event()
        self._pump: threading.Thread | None = None
        self._lock = threading.Lock()
        self._dispatch_lock = threading.Lock()
        self._enum_done = threading.Event()
        self._hashes: dict[str, int] = {}
        self._hash_to_name: dict[int, str] = {}
        self._types: dict[str, int] = {}
        self._values: dict[str, float] = {}
        self._pending_gets: dict[int, str] = {}
        self._next_get_id = 100

    @property
    def available(self) -> bool:
        return self._ready and not self._failed

    @property
    def can_write(self) -> bool:
        return self.available

    def open(self) -> bool:
        if self._ready:
            return True
        if self._failed:
            return False
        try:
            if self._own_connection:
                found = find_simconnect(self.dll_path)
                if found is None:
                    self.trouble = "no SimConnect library was found"
                    self._failed = True
                    return False
                dll = ctypes.WinDLL(str(found))
            else:
                dll = self._dll
            if getattr(dll, "SimConnect_EnumerateInputEvents", None) is None:
                self.trouble = "SimConnect.dll lacks MSFS 2024 InputEvent API"
                self._failed = True
                return False
            if self._own_connection:
                dll.SimConnect_Open.argtypes = [
                    ctypes.POINTER(w.HANDLE), ctypes.c_char_p, w.HWND,
                    w.DWORD, w.HANDLE, w.DWORD]
                dll.SimConnect_Close.argtypes = [w.HANDLE]
                dll.SimConnect_GetNextDispatch.argtypes = [
                    w.HANDLE, ctypes.POINTER(ctypes.POINTER(_Recv)),
                    ctypes.POINTER(w.DWORD)]
                handle = w.HANDLE()
                if dll.SimConnect_Open(ctypes.byref(handle), b"MeridianATC InputEvents",
                                       None, 0, None, 0) != 0:
                    self.trouble = "SimConnect_Open failed"
                    return False
                self._handle = handle
            self._dll = dll
            if not self._own_connection:
                dll.SimConnect_GetNextDispatch.argtypes = [
                    w.HANDLE, ctypes.POINTER(ctypes.POINTER(_Recv)),
                    ctypes.POINTER(w.DWORD)]
            self._dll.SimConnect_EnumerateInputEvents.argtypes = [w.HANDLE, w.DWORD]
            self._dll.SimConnect_GetInputEvent.argtypes = [w.HANDLE, w.DWORD, ctypes.c_uint64]
            self._dll.SimConnect_SetInputEvent.argtypes = [
                w.HANDLE, ctypes.c_uint64, w.DWORD, ctypes.c_void_p]
            if getattr(self._dll, "SimConnect_SubscribeInputEvent", None) is not None:
                self._dll.SimConnect_SubscribeInputEvent.argtypes = [w.HANDLE, ctypes.c_uint64]
            self._ready = True
            self._start_pump()
            self.enumerate()
            return True
        except Exception as exc:
            self.trouble = str(exc)
            self.close()
            self._failed = True
            return False

    def _start_pump(self) -> None:
        if self._pump is not None:
            return
        self._stop.clear()
        self._pump = threading.Thread(target=self._run, name="msfs-input-events", daemon=True)
        self._pump.start()

    def _run(self) -> None:
        while not self._stop.is_set():
            try:
                while self.pump_once():
                    pass
            except Exception:
                log.debug("input event pump raised", exc_info=True)
            self._stop.wait(self.PUMP_S)

    def pump_once(self) -> bool:
        if self._dll is None or self._handle is None:
            return False
        data = ctypes.POINTER(_Recv)()
        size = w.DWORD()
        with self._dispatch_lock:
            if self._dll is None or self._handle is None:
                return False
            if self._dll.SimConnect_GetNextDispatch(
                    self._handle, ctypes.byref(data), ctypes.byref(size)) != 0:
                return False
            if not data:
                return False
            which = data.contents.dwID
            total_size = int(size.value or data.contents.dwSize)
            if total_size < 12:
                return True
            raw_bytes = ctypes.string_at(data, total_size)
        if which == _RECV_ENUMERATE_INPUT_EVENTS:
            self._handle_enum(raw_bytes[12:])
        elif which == _RECV_GET_INPUT_EVENT:
            self._handle_get(raw_bytes[12:])
        elif which == _RECV_SUBSCRIBE_INPUT_EVENT:
            self._handle_subscribe(raw_bytes[12:])
        elif which == _RECV_QUIT:
            self._ready = False
        return True

    def _handle_enum(self, body: bytes) -> None:
        if len(body) < _IE_LIST_HDR_STRUCT.size:
            return
        _req_id, count, entry_no, out_of = _IE_LIST_HDR_STRUCT.unpack_from(body, 0)
        offset = _IE_LIST_HDR_STRUCT.size
        with self._lock:
            for _ in range(count):
                if offset + _IE_DESCRIPTOR_STRUCT.size > len(body):
                    break
                raw_name, hash_id, etype = _IE_DESCRIPTOR_STRUCT.unpack_from(body, offset)
                offset += _IE_DESCRIPTOR_STRUCT.size
                clean = raw_name.split(b"\x00", 1)[0].decode("utf-8", errors="replace").strip()
                if clean:
                    self._hashes[clean] = int(hash_id)
                    self._hash_to_name[int(hash_id)] = clean
                    self._types[clean] = int(etype)
        if out_of == 0 or entry_no + 1 >= out_of:
            self._enum_done.set()

    def _handle_get(self, body: bytes) -> None:
        if len(body) < _IE_GET_HDR_STRUCT.size:
            return
        req_id, etype = _IE_GET_HDR_STRUCT.unpack_from(body, 0)
        val_bytes = body[_IE_GET_HDR_STRUCT.size:]
        with self._lock:
            name = self._pending_gets.pop(int(req_id), "")
            if name and etype == 0 and len(val_bytes) >= 8:
                value = struct.unpack("<d", val_bytes[:8])[0]
                self._values[name] = float(value)

    def _handle_subscribe(self, body: bytes) -> None:
        if len(body) < _IE_SUB_HDR_STRUCT.size:
            return
        hash_id, etype = _IE_SUB_HDR_STRUCT.unpack_from(body, 0)
        val_bytes = body[_IE_SUB_HDR_STRUCT.size:]
        if etype == 0 and len(val_bytes) >= 8:
            value = struct.unpack("<d", val_bytes[:8])[0]
            with self._lock:
                name = self._hash_to_name.get(int(hash_id), "")
                if name:
                    self._values[name] = float(value)

    def enumerate(self, request_id: int = 1, wait_s: float = 0.0) -> bool:
        if not self.available:
            return False
        self._enum_done.clear()
        try:
            ok = self._dll.SimConnect_EnumerateInputEvents(self._handle, int(request_id)) == 0
        except Exception:
            return False
        if ok and wait_s > 0.0:
            self._enum_done.wait(wait_s)
        return ok

    def register_hash(self, name: str, hash_id: int) -> None:
        with self._lock:
            self._hashes[name] = int(hash_id)
            self._hash_to_name[int(hash_id)] = name

    def has(self, name: str) -> bool:
        clean = name[2:] if name.startswith(("B:", "b:")) else name
        with self._lock:
            return clean in self._hashes or name in self._hashes

    def reset_for_aircraft(self) -> None:
        """Clear cached input-event hashes/values and re-enumerate after an aircraft swap."""
        with self._lock:
            self._hashes.clear()
            self._hash_to_name.clear()
            self._types.clear()
            self._values.clear()
            self._pending_gets.clear()
        self.enumerate()

    def request(self, name: str) -> bool:
        if not self.available:
            return False
        clean = name[2:] if name.startswith(("B:", "b:")) else name
        with self._lock:
            hash_id = self._hashes.get(clean)
            if hash_id is None:
                hash_id = self._hashes.get(name)
            if hash_id is None:
                return False
            self._next_get_id += 1
            req_id = self._next_get_id
            self._pending_gets[req_id] = clean
        try:
            ok = self._dll.SimConnect_GetInputEvent(self._handle, req_id, hash_id) == 0
        except Exception:
            ok = False
        if not ok:
            with self._lock:
                self._pending_gets.pop(req_id, None)
        return ok

    def read(self, names) -> dict[str, float]:
        with self._lock:
            return {n: self._values[n] for n in names if n in self._values}

    def write(self, name: str, value: float) -> bool:
        if not self.available:
            return False
        clean = name[2:] if name.startswith(("B:", "b:")) else name
        with self._lock:
            hash_id = self._hashes.get(clean)
            if hash_id is None:
                hash_id = self._hashes.get(name)
        if hash_id is None:
            return False
        payload = ctypes.c_double(float(value))
        try:
            return self._dll.SimConnect_SetInputEvent(
                self._handle, hash_id, ctypes.sizeof(payload),
                ctypes.cast(ctypes.byref(payload), ctypes.c_void_p)) == 0
        except Exception:
            return False

    def close(self) -> None:
        self._ready = False
        self._stop.set()
        pump, self._pump = self._pump, None
        if pump is not None and pump.is_alive():
            pump.join(timeout=1.0)
        if self._own_connection and self._dll is not None and self._handle:
            with contextlib.suppress(Exception):
                self._dll.SimConnect_Close(self._handle)
        self._handle = None


MERIDIAN_WASM_COMMAND = "MeridianATC.Command"
MERIDIAN_WASM_RESPONSE = "MeridianATC.Response"
MERIDIAN_WASM_ROUTE_COMMAND = "MeridianATC.RouteCommand"
MERIDIAN_WASM_ROUTE = "MeridianATC.Route"
ROUTE_MESSAGE_SIZE = 8192
_AREA_WASM_CMD = 2101
_AREA_WASM_RESP = 2102
_AREA_WASM_ROUTE_CMD = 2103
_AREA_WASM_ROUTE = 2104
_DEF_WASM_CMD = 2101
_DEF_WASM_RESP = 2102
_DEF_WASM_ROUTE_CMD = 2103
_DEF_WASM_ROUTE = 2104
_REQ_WASM_RESP = 2102
_REQ_WASM_ROUTE = 2104


class MeridianWasmBridge(Bridge):
    """Bridge to MeridianATC's standalone MSFS WASM module (``MeridianATC.wasm``).

    Provides sequenced RPN calculator-code execution, L:/H:/B: variable writes,
    dispatch response verification, and exact 8.33 kHz COM standby frequency tuning.
    """

    name = "meridian_wasm"
    PUMP_S = 0.05

    def __init__(self, dll_path: str = "", dll=None, handle=None):
        self.dll_path = dll_path
        self._dll = dll
        self._handle = handle
        self._own_connection = dll is None
        self._ready = False
        self._failed = False
        self.trouble = ""
        self._lock = threading.Lock()
        self._dispatch_lock = threading.Lock()
        self._cv = threading.Condition(self._lock)
        self._stop = threading.Event()
        self._pump: threading.Thread | None = None
        self._seq = 0
        self._responses: dict[int, str] = {}
        self._last_response = ""
        self._route_ready = False
        self._route_supported = False
        self._route_packets: dict[int, bytes] = {}
        self._latest_route_packet: bytes | None = None
        self._route_request_seq = 0

    @property
    def available(self) -> bool:
        return self._ready and not self._failed

    @property
    def planned_route_supported(self) -> bool:
        """The MSFS 2024 route module has answered at least once."""
        return self.available and self._route_supported

    @property
    def can_write(self) -> bool:
        return self.available

    @staticmethod
    def format_rpn_command(code: str) -> bytes:
        return f"RPN:{str(code).strip()}".encode()[:_WASM_TEXT_SIZE - 1]

    @staticmethod
    def format_standby_hz_command(hz: int, radio: int = 1) -> bytes:
        prefix = "COM1_STBY_HZ" if int(radio) == 1 else "COM2_STBY_HZ"
        return f"{prefix}:{int(hz)}".encode()[:_WASM_TEXT_SIZE - 1]

    @staticmethod
    def pack_command(seq: int, payload: bytes) -> bytes:
        """Pack a little-endian uint32 sequence header + NUL-padded ASCII command."""
        text = payload[:_WASM_TEXT_SIZE - 1]
        return struct.pack(f"<I{_WASM_TEXT_SIZE}s", int(seq) & 0xFFFFFFFF, text)

    @staticmethod
    def unpack_response(raw: bytes) -> tuple[int, str]:
        """Unpack ``(seq, text)`` from a MeridianATC.Response buffer."""
        if len(raw) < 4:
            return 0, ""
        # Fallback for legacy plain-ASCII responses lacking a 4-byte header
        if raw[:5] in (b"PONG:", b"READ:", b"OK:CO", b"ERR:r") or raw[:3] == b"OK:":
            text = raw.split(b"\x00", 1)[0].decode("utf-8", errors="replace").strip()
            return 0, text
        seq = struct.unpack_from("<I", raw, 0)[0]
        text = raw[4:].split(b"\x00", 1)[0].decode("utf-8", errors="replace").strip()
        return int(seq), text

    def open(self) -> bool:
        if self._ready:
            return True
        if self._failed:
            return False
        try:
            if self._own_connection:
                found = find_simconnect(self.dll_path)
                if found is None:
                    self.trouble = "no SimConnect library was found"
                    self._failed = True
                    return False
                dll = ctypes.WinDLL(str(found))
                _declare(dll)
                handle = w.HANDLE()
                if dll.SimConnect_Open(ctypes.byref(handle), b"MeridianATC WASM",
                                       None, 0, None, 0) != 0:
                    self.trouble = "SimConnect_Open failed"
                    return False
                self._dll = dll
                self._handle = handle
            else:
                _declare(self._dll)

            for area_name, area_id, def_id in (
                (MERIDIAN_WASM_COMMAND.encode("ascii"), _AREA_WASM_CMD, _DEF_WASM_CMD),
                (MERIDIAN_WASM_RESPONSE.encode("ascii"), _AREA_WASM_RESP, _DEF_WASM_RESP),
            ):
                if self._dll.SimConnect_MapClientDataNameToID(
                        self._handle, area_name, area_id) != 0:
                    raise OSError(f"cannot map {area_name.decode('ascii')}")
                if self._dll.SimConnect_AddToClientDataDefinition(
                        self._handle, def_id, 0, MESSAGE_SIZE, 0.0, 0) != 0:
                    raise OSError(f"cannot define {area_name.decode('ascii')}")
            if self._dll.SimConnect_RequestClientData(
                    self._handle, _AREA_WASM_RESP, _REQ_WASM_RESP, _DEF_WASM_RESP,
                    SIMCONNECT_CLIENTDATA_PERIOD_ON_SET, 0, 0, 0, 0) != 0:
                raise OSError("cannot subscribe to MeridianATC.Response")
            # The planned-route module is deliberately optional: it is a
            # second WASM payload because the MSFS 2024 Planned Route API
            # cannot be imported by a module that must still load in MSFS
            # 2020. Failure to map it therefore never condemns the legacy
            # RPN/COM bridge; it only leaves the .pln fallback in use.
            try:
                for area_name, area_id, def_id in (
                    (MERIDIAN_WASM_ROUTE_COMMAND.encode("ascii"), _AREA_WASM_ROUTE_CMD, _DEF_WASM_ROUTE_CMD),
                    (MERIDIAN_WASM_ROUTE.encode("ascii"), _AREA_WASM_ROUTE, _DEF_WASM_ROUTE),
                ):
                    if self._dll.SimConnect_MapClientDataNameToID(
                            self._handle, area_name, area_id) != 0:
                        raise OSError(f"cannot map {area_name.decode('ascii')}")
                    size = MESSAGE_SIZE if area_id == _AREA_WASM_ROUTE_CMD else ROUTE_MESSAGE_SIZE
                    if self._dll.SimConnect_AddToClientDataDefinition(
                            self._handle, def_id, 0, size, 0.0, 0) != 0:
                        raise OSError(f"cannot define {area_name.decode('ascii')}")
                if self._dll.SimConnect_RequestClientData(
                        self._handle, _AREA_WASM_ROUTE, _REQ_WASM_ROUTE,
                        _DEF_WASM_ROUTE, SIMCONNECT_CLIENTDATA_PERIOD_ON_SET,
                        0, 0, 0, 0) == 0:
                    self._route_ready = True
            except Exception:
                log.debug("MSFS planned-route client data is unavailable",
                          exc_info=True)
                self._route_ready = False
            self._ready = True
            self._start_pump()
            if not self.ping(timeout=1.5):
                self.trouble = "MeridianATC WASM module did not answer PING"
                self.close()
                self._failed = True
                return False
            return True
        except Exception as exc:
            self.trouble = str(exc)
            self.close()
            self._failed = True
            return False

    def _start_pump(self) -> None:
        if self._pump is not None:
            return
        self._stop.clear()
        self._pump = threading.Thread(target=self._run, name="meridian-wasm", daemon=True)
        self._pump.start()

    def _run(self) -> None:
        while not self._stop.is_set():
            try:
                while self.pump_once():
                    pass
            except Exception:
                log.debug("meridian wasm pump raised", exc_info=True)
            self._stop.wait(self.PUMP_S)

    def pump_once(self) -> bool:
        if self._dll is None or self._handle is None:
            return False
        data = ctypes.POINTER(_Recv)()
        size = w.DWORD()
        with self._dispatch_lock:
            if self._dll is None or self._handle is None:
                return False
            if self._dll.SimConnect_GetNextDispatch(
                    self._handle, ctypes.byref(data), ctypes.byref(size)) != 0:
                return False
            if not data:
                return False
            which = data.contents.dwID
            if which == _RECV_CLIENT_DATA:
                msg = ctypes.cast(data, ctypes.POINTER(_ClientData)).contents
                request = int(msg.dwRequestID)
                payload_size = max(0, int(msg.dwSize) - _PAYLOAD_AT)
                if request == _REQ_WASM_RESP:
                    carried = min(payload_size, MESSAGE_SIZE)
                    if carried >= 4:
                        seq, text = self.unpack_response(bytes(msg.data[:carried]))
                        with self._cv:
                            self._last_response = text
                            self._responses[seq] = text
                            if len(self._responses) > 256:
                                oldest = next(iter(self._responses))
                                self._responses.pop(oldest, None)
                            self._cv.notify_all()
                elif request == _REQ_WASM_ROUTE:
                    carried = min(payload_size, ROUTE_MESSAGE_SIZE)
                    if carried >= 5:
                        # ``_ClientData`` declares only the legacy 1 KiB
                        # response tail; the route packet deliberately uses
                        # SimConnect's full 8 KiB client-data ceiling. Read
                        # exactly the bytes this message says it carries out
                        # of the original dispatch allocation.
                        raw = ctypes.string_at(
                            ctypes.addressof(msg) + _PAYLOAD_AT, carried)
                        seq = struct.unpack_from("<I", raw, 0)[0]
                        with self._cv:
                            self._route_supported = True
                            self._route_packets[seq] = raw
                            self._latest_route_packet = raw
                            if len(self._route_packets) > 64:
                                oldest = next(iter(self._route_packets))
                                self._route_packets.pop(oldest, None)
                            self._cv.notify_all()
            elif which == _RECV_QUIT:
                self._ready = False
            return True

    def _send_packet(self, payload: bytes) -> tuple[bool, int]:
        if not self.available or not payload:
            return False, 0
        with self._lock:
            self._seq = (self._seq + 1) & 0xFFFFFFFF
            if self._seq == 0:
                self._seq = 1
            seq = self._seq
            self._responses.pop(seq, None)
        packed = self.pack_command(seq, payload)
        buf = (ctypes.c_ubyte * MESSAGE_SIZE).from_buffer_copy(packed)
        try:
            with self._lock:
                ok = self._dll.SimConnect_SetClientData(
                    self._handle, _AREA_WASM_CMD, _DEF_WASM_CMD,
                    0, 0, MESSAGE_SIZE, ctypes.cast(buf, ctypes.c_void_p)) == 0
            return ok, seq
        except Exception:
            return False, 0

    def _send_raw(self, payload: bytes) -> bool:
        ok, _seq = self._send_packet(payload)
        return ok

    def _send_route_packet(self, payload: bytes) -> tuple[bool, int]:
        """Send a command to the optional MSFS 2024 planned-route module."""
        if not self.available or not self._route_ready or not payload:
            return False, 0
        with self._lock:
            self._seq = (self._seq + 1) & 0xFFFFFFFF
            if self._seq == 0:
                self._seq = 1
            seq = self._seq
            self._route_packets.pop(seq, None)
        packed = self.pack_command(seq, payload)
        buf = (ctypes.c_ubyte * MESSAGE_SIZE).from_buffer_copy(packed)
        try:
            with self._lock:
                ok = self._dll.SimConnect_SetClientData(
                    self._handle, _AREA_WASM_ROUTE_CMD, _DEF_WASM_ROUTE_CMD,
                    0, 0, MESSAGE_SIZE, ctypes.cast(buf, ctypes.c_void_p)) == 0
            return ok, seq
        except Exception:
            return False, 0

    def request_planned_route(self) -> bool:
        """Ask the MSFS 2024 route module to publish the current EFB route."""
        ok, seq = self._send_route_packet(b"ROUTE")
        if ok:
            with self._cv:
                self._route_request_seq = seq
        return ok

    def planned_route_reply(self) -> bytes | None:
        """The answer to the last ``request_planned_route``, once."""
        with self._cv:
            seq = self._route_request_seq
            if not seq:
                return None
            packet = self._route_packets.pop(seq, None)
            if packet is not None:
                self._route_request_seq = 0
            return packet

    def read_planned_route(self, timeout: float = 1.0) -> bytes | None:
        """Request the EFB route and wait briefly for that answer's bytes."""
        ok, seq = self._send_route_packet(b"ROUTE")
        if not ok:
            return None
        deadline = time.monotonic() + timeout
        with self._cv:
            while time.monotonic() < deadline:
                packet = self._route_packets.pop(seq, None)
                if packet is not None:
                    return packet
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    break
                self._cv.wait(timeout=remaining)
        return None

    def latest_planned_route(self) -> bytes | None:
        """The newest planned-route packet, including broadcast pushes."""
        with self._cv:
            if self._latest_route_packet is None:
                return None
            return bytes(self._latest_route_packet)

    def _await_response(self, seq: int, timeout: float = 1.0) -> str:
        deadline = time.monotonic() + timeout
        with self._cv:
            while time.monotonic() < deadline:
                if seq in self._responses:
                    return self._responses.pop(seq)
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    break
                self._cv.wait(timeout=remaining)
            return ""

    def ping(self, timeout: float = 1.5) -> bool:
        ok, seq = self._send_packet(b"PING")
        if not ok:
            return False
        reply = self._await_response(seq, timeout=timeout)
        if not reply and timeout > 0:
            with self._cv:
                if self._last_response.startswith("PONG:"):
                    return True
        return reply.startswith("PONG:")

    def execute_rpn(self, code: str, *, wait_reply: bool = False, timeout: float = 1.0) -> bool:
        if not str(code or "").strip():
            return False
        ok, seq = self._send_packet(self.format_rpn_command(code))
        if not ok:
            return False
        if wait_reply:
            reply = self._await_response(seq, timeout=timeout)
            return reply.startswith("OK:")
        return True

    def set_com_standby_hz(self, hz: int, radio: int = 1, *,
                           wait_reply: bool = False, timeout: float = 1.0) -> bool:
        if radio not in (1, 2) or not (118_000_000 <= int(hz) <= 136_999_999):
            return False
        ok, seq = self._send_packet(self.format_standby_hz_command(int(hz), radio=radio))
        if not ok:
            return False
        if wait_reply:
            reply = self._await_response(seq, timeout=timeout)
            return reply.startswith("OK:")
        return True

    def write(self, name: str, value: float) -> bool:
        var = name if ":" in name else f"L:{name}"
        return self.execute_rpn(f"{float(value)} (>{var})")

    def close(self) -> None:
        self._ready = False
        self._route_ready = False
        self._route_supported = False
        self._stop.set()
        pump, self._pump = self._pump, None
        if pump is not None and pump.is_alive():
            pump.join(timeout=1.0)
        with self._cv:
            self._responses.clear()
            self._route_packets.clear()
            self._latest_route_packet = None
            self._route_request_seq = 0
            self._last_response = ""
            self._cv.notify_all()
        if self._own_connection and self._dll is not None and self._handle:
            with contextlib.suppress(Exception):
                self._dll.SimConnect_Close(self._handle)
        self._handle = None


def open_bridge(kind: str = "auto", path: str = "", simconnect=None,
                client: str = "MeridianATC", dll_path: str = "") -> Bridge:
    """The best bridge available, or one that politely has nothing.

    ``auto`` prefers a file if one is configured and present, because a file
    that exists was put there on purpose; then plain SimConnect, which needs
    nothing installed on any modern simulator; and MobiFlight last, for the
    machines where direct definitions do not reach.

    ``simconnect`` is the session flying the aeroplane. It is accepted and
    not used: both live bridges run their own connection and message pump,
    and borrowing this one meant the values were delivered to a dispatcher
    that drops them.
    """
    kind = (kind or "auto").lower()

    if kind in ("file", "auto") and path:
        bridge = FileBridge(path)
        if bridge.available or kind == "file":
            return bridge

    nothing = Bridge()
    if kind in ("direct", "simconnect", "auto"):
        bridge = DirectBridge(dll_path=dll_path)
        if bridge.open():
            return bridge
        nothing.trouble = bridge.trouble
        bridge.close()

    if kind in ("mobiflight", "auto"):
        bridge = MobiFlightBridge(client=client, dll_path=dll_path)
        if bridge.open():
            return bridge
        # Why it did not work travels with the nothing, so that the
        # diagnostic can name the actual cause rather than the commonest one.
        nothing.trouble = bridge.trouble or nothing.trouble
        bridge.close()

    if kind == "meridian_wasm":
        bridge = MeridianWasmBridge(dll_path=dll_path)
        if bridge.open():
            return bridge
        nothing.trouble = bridge.trouble or nothing.trouble
        bridge.close()

    if kind == "input_events":
        bridge = InputEventBridge(dll_path=dll_path)
        if bridge.open():
            return bridge
        nothing.trouble = bridge.trouble or nothing.trouble
        bridge.close()

    return nothing


def open_wasm_bridge(dll_path: str = "") -> MeridianWasmBridge | None:
    """Open the MeridianATC MSFS WASM bridge if installed and responding."""
    bridge = MeridianWasmBridge(dll_path=dll_path)
    if bridge.open():
        return bridge
    bridge.close()
    return None


def open_input_event_bridge(dll_path: str = "") -> InputEventBridge | None:
    """Open the MSFS 2024 InputEvent bridge if supported by SimConnect."""
    bridge = InputEventBridge(dll_path=dll_path)
    if bridge.open():
        return bridge
    bridge.close()
    return None


__all__ = ["Bridge", "FileBridge", "DirectBridge", "MobiFlightBridge",
           "InputEventBridge", "MeridianWasmBridge", "open_bridge",
           "open_wasm_bridge", "open_input_event_bridge", "find_simconnect",
           "MF_COMMAND", "MF_RESPONSE", "MF_LVARS",
           "MERIDIAN_WASM_COMMAND", "MERIDIAN_WASM_RESPONSE",
           "MESSAGE_SIZE", "MAX_VARS", "VALUE_SIZE"]
