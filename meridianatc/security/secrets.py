"""API keys stored under Windows DPAPI, tied to the logged-in account.

A port of StormATC's ``DpapiSecretStore``. DPAPI ties the ciphertext to the
Windows user, so the file is unreadable by other accounts and useless if
copied elsewhere -- the right trade for a desktop program: no master
password, no key material in the repository, no credential service to run.

The rules the store keeps:

* a key never appears in ``config.yaml``, in SQLite, in a log, in an
  exception message, or in a diagnostics export;
* the only way a key leaves the store is through :meth:`SecretStore.get`,
  straight into an Authorization header;
* a store that cannot be decrypted -- copied from another machine, or
  corrupted -- is treated as empty rather than failing the program.

On a platform without DPAPI the same file is written with owner-only
permissions and a warning is logged once; the contract is unchanged.
"""

from __future__ import annotations

import contextlib
import ctypes
import ctypes.wintypes as w
import json
import logging
import os
import threading
from pathlib import Path

log = logging.getLogger(__name__)

#: Additional entropy mixed into the DPAPI protection. Not a secret -- it is
#: compiled into the program -- but it scopes the ciphertext to MeridianATC
#: so another application running as the same user cannot trivially decrypt.
ENTROPY = b"MeridianATC.SecretStore.v1"


# --------------------------------------------------------------------------
# DPAPI
# --------------------------------------------------------------------------


class _Blob(ctypes.Structure):
    _fields_ = [("cbData", w.DWORD), ("pbData", ctypes.POINTER(ctypes.c_char))]


def _dpapi_protect(plaintext: bytes) -> bytes:
    """CryptProtectData under the current user. Raises OSError on failure."""
    in_buffer = ctypes.create_string_buffer(plaintext, len(plaintext))
    in_blob = _Blob(len(plaintext), ctypes.cast(in_buffer,
                                                ctypes.POINTER(ctypes.c_char)))
    entropy_buffer = ctypes.create_string_buffer(ENTROPY, len(ENTROPY))
    entropy_blob = _Blob(len(ENTROPY), ctypes.cast(
        entropy_buffer, ctypes.POINTER(ctypes.c_char)))
    out_blob = _Blob()
    if not ctypes.windll.crypt32.CryptProtectData(
            ctypes.byref(in_blob), None, ctypes.byref(entropy_blob),
            None, None, 0, ctypes.byref(out_blob)):
        raise ctypes.WinError()
    try:
        return ctypes.string_at(out_blob.pbData, out_blob.cbData)
    finally:
        ctypes.windll.kernel32.LocalFree(out_blob.pbData)


def _dpapi_unprotect(protected: bytes) -> bytes:
    """CryptUnprotectData under the current user. Raises OSError on failure."""
    in_buffer = ctypes.create_string_buffer(protected, len(protected))
    in_blob = _Blob(len(protected), ctypes.cast(in_buffer,
                                                ctypes.POINTER(ctypes.c_char)))
    entropy_buffer = ctypes.create_string_buffer(ENTROPY, len(ENTROPY))
    entropy_blob = _Blob(len(ENTROPY), ctypes.cast(
        entropy_buffer, ctypes.POINTER(ctypes.c_char)))
    out_blob = _Blob()
    if not ctypes.windll.crypt32.CryptUnprotectData(
            ctypes.byref(in_blob), None, ctypes.byref(entropy_blob),
            None, None, 0, ctypes.byref(out_blob)):
        raise ctypes.WinError()
    try:
        return ctypes.string_at(out_blob.pbData, out_blob.cbData)
    finally:
        ctypes.windll.kernel32.LocalFree(out_blob.pbData)


def dpapi_available() -> bool:
    """Whether CryptProtectData exists on this platform."""
    return os.name == "nt" and hasattr(
        getattr(ctypes, "windll", None) or (), "crypt32")


def mask(secret: str | None) -> str:
    """A secret for display: first four and last four, the middle elided.

    Short values are masked entirely -- showing six of eight characters
    would leak most of the secret.
    """
    if not secret:
        return ""
    if len(secret) <= 12:
        return "•" * min(len(secret), 16)
    return f"{secret[:4]}{'•' * 12}{secret[-4:]}"


class SecretStore:
    """A dictionary of named secrets, DPAPI-protected, on disk.

    ``secrets.dat`` under the data root. Writes go through a temporary file
    so an interrupted write cannot leave a truncated store that would
    silently lose every key.
    """

    def __init__(self, path: str | Path):
        self.path = Path(path)
        self._lock = threading.Lock()
        self._protected = dpapi_available()
        if not self._protected:
            log.warning("DPAPI is unavailable on this platform; secrets are "
                        "stored in an owner-only file instead")

    # -- the contract ---------------------------------------------------

    def get(self, key: str) -> str | None:
        with self._lock:
            return self._load().get(key)

    def set(self, key: str, value: str) -> None:
        if not key or not key.strip():
            raise ValueError("a secret needs a name")
        if value is None:
            raise ValueError("a secret needs a value")
        with self._lock:
            secrets = self._load(strict=True)
            secrets[key] = value
            self._save(secrets)
        # The name is safe to log; the value must never reach a log sink.
        log.info("stored secret %r", key)

    def remove(self, key: str) -> bool:
        with self._lock:
            secrets = self._load(strict=True)
            if key not in secrets:
                return False
            del secrets[key]
            self._save(secrets)
        log.info("removed secret %r", key)
        return True

    def has(self, key: str) -> bool:
        with self._lock:
            return key in self._load()

    def keys(self) -> list[str]:
        """The names held, never the values."""
        with self._lock:
            return sorted(self._load())

    # -- the file ---------------------------------------------------------

    def _load(self, *, strict: bool = False) -> dict[str, str]:
        if not self.path.is_file():
            return {}
        try:
            raw = self.path.read_bytes()
            if self._protected:
                raw = _dpapi_unprotect(raw)
            secrets = json.loads(raw.decode("utf-8"))
            if not isinstance(secrets, dict):
                raise ValueError("secret store root is not a dict")
            if not all(isinstance(key, str) and isinstance(value, str)
                       for key, value in secrets.items()):
                raise ValueError("secret store entries must be strings")
            return secrets
        except FileNotFoundError:
            return {}
        except Exception as exc:
            # The exception's own message is not logged: it can echo input.
            log.warning("the secret store could not be read; refusing to "
                        "overwrite existing data on write")
            if strict:
                raise RuntimeError("secret store unreadable") from exc
            return {}

    def _save(self, secrets: dict[str, str]) -> None:
        import tempfile

        self.path.parent.mkdir(parents=True, exist_ok=True)
        raw = json.dumps(secrets, separators=(",", ":")).encode("utf-8")
        if self._protected:
            raw = _dpapi_protect(raw)
        fd, tmp_name = tempfile.mkstemp(
            prefix=f".{self.path.name}.", suffix=".tmp", dir=self.path.parent)
        temp = Path(tmp_name)
        try:
            if not self._protected:
                with contextlib.suppress(OSError):
                    os.chmod(temp, 0o600)
            with os.fdopen(fd, "wb") as handle:
                handle.write(raw)
                handle.flush()
                os.fsync(handle.fileno())
            os.replace(temp, self.path)
        except Exception:
            with contextlib.suppress(OSError):
                temp.unlink(missing_ok=True)
            raise


class InMemorySecretStore:
    """The same contract, holding nothing. For tests and offline runs."""

    def __init__(self):
        self._secrets: dict[str, str] = {}

    def get(self, key: str) -> str | None:
        return self._secrets.get(key)

    def set(self, key: str, value: str) -> None:
        self._secrets[key] = value

    def remove(self, key: str) -> bool:
        return self._secrets.pop(key, None) is not None

    def has(self, key: str) -> bool:
        return key in self._secrets

    def keys(self) -> list[str]:
        return sorted(self._secrets)


_default: SecretStore | None = None
_default_lock = threading.Lock()


def default_store() -> SecretStore:
    """The store the application uses: ``secrets.dat`` at the data root."""
    global _default
    with _default_lock:
        if _default is None:
            from ..paths import data_root
            _default = SecretStore(data_root() / "secrets.dat")
        return _default


def ai_secret_path(provider: str, host: str = "") -> str:
    """The provider- and endpoint-scoped store path for an AI key.

    A key entered for one provider is never sent to another. A custom
    endpoint has no official pin, so its key is also bound to the exact
    URL it was entered for: changing ``ai.host`` makes the old key
    unavailable instead of forwarding it to the new host.
    """
    provider = (provider or "none").strip().lower()
    if provider != "custom":
        return f"ai.api_key.{provider}"
    import hashlib
    digest = hashlib.sha256((host or "").strip().lower().rstrip("/").encode()).hexdigest()[:16]
    return f"ai.api_key.custom.{digest}"


def resolve_secret(config, path: str, env: str | tuple[str, ...] | list[str]
                   | dict | None = "", store=None) -> str:
    """The one order every credential resolves in.

    A key saved through the Settings screen lives in the DPAPI store and
    wins, because it is the most recent deliberate act; an environment
    variable next, for headless runs; and the ``config.yaml`` value last,
    kept working for whoever wrote one there by hand. ``env`` may be one
    variable name or several names to try in order (a mapping contributes
    its values).
    """
    secret_store = default_store() if store is None else store
    try:
        stored = secret_store.get(path)
    except Exception:
        stored = None
    if stored:
        return stored
    if isinstance(env, str):
        names: tuple[str, ...] = (env,) if env else ()
    elif isinstance(env, dict):
        names = tuple(name for name in env.values()
                      if isinstance(name, str) and name)
    elif env:
        names = tuple(str(name) for name in env if name)
    else:
        names = ()
    for name in names:
        value = os.environ.get(name, "")
        if value:
            return value
    from ..config import get_path
    try:
        value = get_path(config, path)
    except Exception:
        value = ""
    # Provider keys entered in config.yaml live at ``ai.api_key`` while the
    # store path is provider-scoped (``ai.api_key.openai``).
    if not value and path.startswith("ai.api_key."):
        try:
            value = get_path(config, "ai.api_key")
        except Exception:
            value = ""
    return str(value) if value else ""
