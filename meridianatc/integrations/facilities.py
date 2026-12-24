"""Asking the simulator what an airport's frequencies actually are.

The worldwide dataset this ships with is community-maintained and it is thin.
Charles de Gaulle carries nine frequencies in it; the simulator has thirty, and
four of the nine are not frequencies the simulator has ever heard of. A pilot
comparing the panel against the sim's own ATC menu sees two different airports,
and the sim is the one they have to talk to.

So when the simulator is running, it is the authority. This asks it directly,
through SimConnect's facility API, and what comes back replaces what was
published for that airport.

Two things make that harder than it sounds.

*The facility API is not in every SimConnect.* The library bundled with the
Python wrapper is an old one that exports the aircraft calls and not
``SimConnect_RequestFacilityData``. A modern one ships with the MSFS SDK and
with the simulator itself, so this looks for one that has the call and does
nothing at all when it cannot find one. A missing library is a reason to fall
back to the published data, never a reason to fail.

*The answer arrives in pieces.* A facility request is answered by one message
per frequency on the simulator's dispatch queue, followed by an end marker.
This opens its own SimConnect session for that rather than borrowing the one
flying the aeroplane, so a slow reply cannot stall the situation loop, and it
closes it again when it is done.
"""

from __future__ import annotations

import ctypes
import ctypes.wintypes as w
import logging
import os
import re
import string
import struct
import threading
import time
from dataclasses import dataclass
from pathlib import Path

log = logging.getLogger(__name__)

# The call that decides whether a library is any use to us.
NEEDS = "SimConnect_RequestFacilityData"

# Where a SimConnect with the facility API is usually found. The SDK is the
# reliable one; the others are where the simulator and its add-ons put theirs.
SEARCH: tuple[str, ...] = (
    r"C:\MSFS 2024 SDK\SimConnect SDK\lib\SimConnect.dll",
    r"C:\MSFS SDK\SimConnect SDK\lib\SimConnect.dll",
    r"C:\MSFS2024 SDK\SimConnect SDK\lib\SimConnect.dll",
    r"C:\Program Files\MSFS SDK\SimConnect SDK\lib\SimConnect.dll",
    r"C:\Program Files (x86)\Steam\steamapps\common"
    r"\MicrosoftFlightSimulator2024\SimConnect.dll",
    r"C:\Program Files (x86)\Steam\steamapps\common"
    r"\MicrosoftFlightSimulator\SimConnect.dll",
)

# What the simulator calls each kind of frequency, and what we call it. The
# numbers are SimConnect's own; they were read back from a running simulator
# and checked against fields whose frequencies are known.
POSITIONS: dict[int, str] = {
    1: "ATIS",
    2: "CTAF",       # MULTICOM, which is a common traffic frequency
    3: "CTAF",       # UNICOM, likewise
    4: "CTAF",
    5: "GND",
    6: "TWR",
    7: "DEL",
    8: "APP",
    9: "DEP",
    10: "CTR",
    11: "INFO",      # flight service
    12: "AWOS",
    13: "AWOS",      # ASOS, which is the same thing to a pilot
    14: "DEL",       # clearance pre-taxi
    15: "DEL",       # remote clearance delivery
}

# The simulator's common-traffic types (MULTICOM, UNICOM, CTAF) also carry
# the aerodrome information services: Kortrijk's AFIS comes back as one of
# them, named "KORTRIJK INFORMATION". The type alone filed it as a traffic
# frequency, so its AFIS was never reached. The name decides, with the words
# the published data's descriptions use for the same thing
# (navdata.build.POSITION_MAP) -- and a name that says it is a traffic
# frequency stays one, "UNICOM RADIO" included.
_TRAFFIC_KINDS = frozenset({2, 3, 4})
_INFORMATION_WORDS = re.compile(
    r"(?<![A-Z0-9])(?:INFORMATION|INFO|AFIS|FIS|RADIO|RDO|A/G)(?![A-Z0-9])")
_TRAFFIC_WORDS = re.compile(
    r"(?<![A-Z0-9])(?:UNICOM|UNIC|MULTICOM|CTAF|TRAFFIC|ATF|TIBA|SAFETYCOM)"
    r"(?![A-Z0-9])")


def position_for(kind: int, name: str) -> str | None:
    """Our position for a simulator frequency: its type, read with its name
    where the type is one the simulator shares between a traffic frequency
    and an information service."""
    position = POSITIONS.get(int(kind))
    if position == "CTAF" and int(kind) in _TRAFFIC_KINDS:
        said = " ".join((name or "").upper().split())
        if _INFORMATION_WORDS.search(said) and not _TRAFFIC_WORDS.search(said):
            return "INFO"
    return position


# SimConnect message ids, from the SDK header.
_RECV_EXCEPTION = 1
_RECV_QUIT = 3
_RECV_FACILITY_DATA = 28
_RECV_FACILITY_DATA_END = 29

_DEF_ID = 0x5701
_REQ_ID = 0x5702


class _Recv(ctypes.Structure):
    _fields_ = [("dwSize", w.DWORD), ("dwVersion", w.DWORD), ("dwID", w.DWORD)]


class _FacilityData(_Recv):
    _fields_ = [
        ("UserRequestId", w.DWORD),
        ("UniqueRequestId", w.DWORD),
        ("ParentUniqueRequestId", w.DWORD),
        ("Type", w.DWORD),
        ("IsListItem", w.DWORD),
        ("ItemIndex", w.DWORD),
        ("ListSize", w.DWORD),
    ]


@dataclass(frozen=True)
class Frequency:
    """One frequency, as the simulator has it."""

    position: str            # our name for it: GND, TWR, APP...
    mhz: float               # the channel as the radio shows it
    name: str                # what the simulator calls the facility
    kind: int                # the simulator's own type number


def _discover_simconnect_paths() -> list[str]:
    """Build dynamic candidate SimConnect.dll paths (SDK env vars, Steam VDF, Xbox/Store)."""
    discovered: list[str] = []
    for env_key in ("MSFS2024_SDK", "MSFS_SDK"):
        sdk_root = os.environ.get(env_key, "").strip()
        if sdk_root:
            discovered.append(str(Path(sdk_root) / "SimConnect SDK" / "lib" / "SimConnect.dll"))
    # Check Steam libraryfolders.vdf across typical Steam roots.
    steam_roots = [
        Path(os.environ.get("PROGRAMFILES(X86)", r"C:\Program Files (x86)")) / "Steam",
        Path(os.environ.get("PROGRAMFILES", r"C:\Program Files")) / "Steam",
    ]
    lib_roots: list[Path] = []
    for steam in steam_roots:
        vdf = steam / "steamapps" / "libraryfolders.vdf"
        if steam.is_dir():
            lib_roots.append(steam)
        if vdf.is_file():
            try:
                text = vdf.read_text(encoding="utf-8", errors="replace")
                for match in re.finditer(r'"path"\s+"([^"]+)"', text):
                    lib_roots.append(Path(match.group(1).replace("\\\\", "\\")))
            except OSError:
                pass
    for lib in lib_roots:
        for game in ("MicrosoftFlightSimulator2024", "MicrosoftFlightSimulator", "Limitless"):
            discovered.append(str(lib / "steamapps" / "common" / game / "SimConnect.dll"))
    # Check XboxGames / MS Store folders across available drive letters.
    for drive in string.ascii_uppercase:
        root = Path(f"{drive}:\\")
        if not root.is_dir():
            continue
        for folder in (
            root / "XboxGames" / "Microsoft Flight Simulator 2024" / "Content",
            root / "XboxGames" / "Microsoft Flight Simulator" / "Content",
            root / "MSFS 2024 SDK" / "SimConnect SDK" / "lib",
            root / "MSFS SDK" / "SimConnect SDK" / "lib",
        ):
            discovered.append(str(folder / "SimConnect.dll"))
    return discovered


_FIND_LOCK = threading.Lock()
_FIND_CACHE: dict[str, Path | None] = {}


def invalidate_simconnect_cache() -> None:
    """Clear cached SimConnect.dll discovery results."""
    with _FIND_LOCK:
        _FIND_CACHE.clear()


def find_simconnect(extra: str = "") -> Path | None:
    """A SimConnect library that can answer facility questions, if there is one.

    ``extra`` is tried first, so a pilot with the library somewhere unusual can
    say where in the config rather than being told it is missing.
    """
    cache_key = os.path.expandvars(extra or "")
    with _FIND_LOCK:
        if cache_key in _FIND_CACHE:
            return _FIND_CACHE[cache_key]
    candidates = [extra] if extra else []
    candidates += list(SEARCH)
    candidates += _discover_simconnect_paths()
    seen = set()
    found: Path | None = None
    for candidate in candidates:
        if not candidate or candidate in seen:
            continue
        seen.add(candidate)
        path = Path(os.path.expandvars(candidate))
        if not path.is_file():
            continue
        try:
            library = ctypes.WinDLL(str(path))
            getattr(library, NEEDS)
        except (OSError, AttributeError):
            continue
        found = path
        break
    with _FIND_LOCK:
        _FIND_CACHE[cache_key] = found
    return found


class SimFacilities:
    """The simulator's own view of what is on the radio at an airport."""

    # A facility request is answered in well under a second on a running
    # simulator. Past this it is not coming.
    TIMEOUT_S = 8.0

    def __init__(self, dll_path: str = ""):
        self.dll_path = dll_path
        self._dll = None
        self._handle = None
        self._cache: dict[str, list[Frequency]] = {}
        self._retry_at: dict[str, float] = {}
        self._next_req_id = _REQ_ID
        self._failed = False
        self._ask_lock = threading.Lock()

    @property
    def available(self) -> bool:
        return self._handle is not None and not self._failed

    def open(self) -> bool:
        """Find a library, connect, and describe the shape we want back."""
        with self._ask_lock:
            if self.available:
                return True
            found = find_simconnect(self.dll_path)
            if found is None:
                log.info("no SimConnect library with the facility API; "
                         "the published frequencies will be used")
                return False
            try:
                dll = ctypes.WinDLL(str(found))
                dll.SimConnect_Open.argtypes = [
                    ctypes.POINTER(w.HANDLE), ctypes.c_char_p, w.HWND,
                    w.DWORD, w.HANDLE, w.DWORD]
                dll.SimConnect_AddToFacilityDefinition.argtypes = [
                    w.HANDLE, w.DWORD, ctypes.c_char_p]
                dll.SimConnect_RequestFacilityData.argtypes = [
                    w.HANDLE, w.DWORD, w.DWORD, ctypes.c_char_p, ctypes.c_char_p]
                dll.SimConnect_GetNextDispatch.argtypes = [
                    w.HANDLE, ctypes.POINTER(ctypes.POINTER(_Recv)),
                    ctypes.POINTER(w.DWORD)]
                dll.SimConnect_Close.argtypes = [w.HANDLE]

                handle = w.HANDLE()
                if dll.SimConnect_Open(ctypes.byref(handle), b"MeridianATC facilities",
                                       None, 0, None, 0) != 0:
                    return False

                for field in (b"OPEN AIRPORT", b"OPEN FREQUENCY", b"TYPE",
                              b"FREQUENCY", b"NAME", b"CLOSE FREQUENCY",
                              b"CLOSE AIRPORT"):
                    if dll.SimConnect_AddToFacilityDefinition(
                            handle, _DEF_ID, field) != 0:
                        dll.SimConnect_Close(handle)
                        log.info("the simulator would not accept the facility "
                                 "definition")
                        return False
            except Exception:
                log.info("could not open a facility connection", exc_info=True)
                return False

            self._dll = dll
            self._handle = handle
            self._failed = False
            return True

    def close(self) -> None:
        with self._ask_lock:
            if self._dll is not None and self._handle is not None:
                try:
                    self._dll.SimConnect_Close(self._handle)
                except Exception:
                    log.debug("closing the facility connection raised",
                              exc_info=True)
            self._dll = self._handle = None
            self._failed = False

    def frequencies(self, icao: str) -> list[Frequency]:
        """Every frequency the simulator has at this airport.

        Empty means it could not be asked or the airport is not in the
        simulator, which are both reasons to keep the published data.
        """
        icao = (icao or "").strip().upper()
        if not icao:
            return []
        with self._ask_lock:
            if icao in self._cache:
                return self._cache[icao]
            if not self.available or time.monotonic() < self._retry_at.get(icao, 0.0):
                return []

            try:
                found, complete = self._ask(icao)
            except Exception:
                log.info("asking the simulator about %s raised", icao,
                         exc_info=True)
                self._failed = True
                return []
            if complete:
                self._cache[icao] = found
                self._retry_at.pop(icao, None)
                return found
            # A timeout/disconnect/exception leaves only a prefix of the
            # airport's frequencies. Returning that subset made the caller
            # replace the complete published list with it (and archive the
            # rest); incomplete answers are no answer.
            self._retry_at[icao] = time.monotonic() + 30.0
            return []

    def _ask(self, icao: str) -> tuple[list[Frequency], bool]:
        dll, handle = self._dll, self._handle
        self._next_req_id += 1
        req_id = self._next_req_id
        if dll.SimConnect_RequestFacilityData(
                handle, _DEF_ID, req_id, icao.encode("ascii", "ignore"),
                b"") != 0:
            return [], False

        found: list[Frequency] = []
        complete = False
        data = ctypes.POINTER(_Recv)()
        size = w.DWORD()
        deadline = time.monotonic() + self.TIMEOUT_S
        while time.monotonic() < deadline:
            if dll.SimConnect_GetNextDispatch(
                    handle, ctypes.byref(data), ctypes.byref(size)) != 0 \
                    or not data:
                time.sleep(0.01)
                continue
            which = data.contents.dwID
            if which == _RECV_FACILITY_DATA:
                if int(data.contents.dwSize) < ctypes.sizeof(_FacilityData):
                    continue
                block = ctypes.cast(data, ctypes.POINTER(_FacilityData)).contents
                if int(block.UserRequestId) != req_id:
                    continue
                one = self._read(data)
                if one is not None:
                    found.append(one)
            elif which == _RECV_FACILITY_DATA_END:
                complete = True
                break
            elif which == _RECV_QUIT:
                self._failed = True
                break
            elif which == _RECV_EXCEPTION:
                break
        return found, complete

    @staticmethod
    def _read(data) -> Frequency | None:
        """One frequency out of one message."""
        block = ctypes.cast(data, ctypes.POINTER(_FacilityData)).contents
        length = int(block.dwSize) - ctypes.sizeof(_FacilityData)
        if length < 8:
            return None
        raw = ctypes.string_at(
            ctypes.addressof(block) + ctypes.sizeof(_FacilityData), length)
        kind, hertz = struct.unpack("<ii", raw[:8])
        name = raw[8:].split(b"\x00")[0].decode("utf-8", "replace").strip()
        position = position_for(int(kind), name)
        if position is None or hertz <= 0:
            return None
        return Frequency(position=position,
                         mhz=round(hertz / 1_000_000.0, 3),
                         name=name, kind=int(kind))

    def describe(self) -> str:
        if not self.available:
            return "airport frequencies: from the published data"
        return (f"airport frequencies: from the simulator "
                f"({len(self._cache)} airports read)")


__all__ = ["SimFacilities", "Frequency", "find_simconnect",
           "invalidate_simconnect_cache", "POSITIONS",
           "position_for",
           "SEARCH", "NEEDS"]
