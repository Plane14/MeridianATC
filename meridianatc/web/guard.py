"""Localhost origin guard primitives for the MeridianATC panel."""

from __future__ import annotations

import ipaddress
import socket
from urllib.parse import urlsplit

_LOCAL_HOSTS = {"127.0.0.1", "localhost", "::1"}


def _host_name(host: str) -> str:
    raw = (host or "").strip()
    if raw.startswith("[") and "]" in raw:
        return raw[1:raw.index("]")].lower()
    return raw.split(":", 1)[0].strip("[]").lower()


def _is_loopback_host(host: str) -> bool:
    name = _host_name(host)
    if not name:
        return False
    try:
        return ipaddress.ip_address(name).is_loopback
    except ValueError:
        return name in _LOCAL_HOSTS


def _host_ok(host: str) -> bool:
    """Whether the addressed Host is one a DNS answer cannot fake.

    An IP literal cannot be re-bound, and neither can this machine's own
    name; a stranger's domain pointed at loopback is what DNS rebinding
    is, so any other name is refused.
    """
    raw = (host or "").strip()
    if not raw:
        return True                        # HTTP/1.0 carries no Host
    try:
        _ = urlsplit(f"http://{raw}").port
    except ValueError:
        return False
    name = _host_name(raw)
    if not name:
        return False
    try:
        ipaddress.ip_address(name)
        return True
    except ValueError:
        pass
    return name in _LOCAL_HOSTS or name == socket.gethostname().lower()


def _host_port(host: str) -> int | None:
    raw = (host or "").strip()
    if not raw:
        return None
    try:
        return urlsplit(f"http://{raw}").port
    except ValueError:
        return None


def _origin_ok(origin: str, host: str = "") -> bool:
    """Whether the page a request came from is one that may call the API."""
    raw_host = (host or "").strip()
    if origin.strip().lower() == "null":
        # Any website can produce Origin: null (sandboxed iframe, data: URL,
        # redirect), so reject it whenever a real Host header is present.
        # Empty Host is kept only for HTTP/1.0 / direct unit-test callers
        # without Sec-Fetch-Site.
        return not raw_host
    try:
        parts = urlsplit(origin)
        port = parts.port
    except ValueError:
        return False
    if parts.scheme == "coui":
        # The simulator's toolbar panel only talks to the loopback API.
        return not raw_host or _is_loopback_host(raw_host)
    if parts.scheme not in ("http", "https"):
        return False
    name = (parts.hostname or "").lower()
    if name in _LOCAL_HOSTS:
        if not raw_host:
            return True
        if not _is_loopback_host(raw_host):
            return False
        hp = _host_port(raw_host)
        default_port = 443 if parts.scheme == "https" else 80
        effective_port = port if port is not None else default_port
        effective_host_port = hp if hp is not None else default_port
        return effective_port == effective_host_port
    # A page this server itself served comes back with the request's own
    # host -- that is how the panel works over the LAN (--host 0.0.0.0).
    return bool(raw_host) and (parts.netloc.lower() == raw_host.lower())


def _same_machine(scope) -> bool:
    """Whether an ASGI request may reach the API under the origin rules."""
    headers = {key.lower(): value
               for key, value in scope.get("headers") or ()}
    host = headers.get(b"host", b"").decode("latin-1")
    if not _host_ok(host):
        return False
    sec_fetch_site = headers.get(b"sec-fetch-site", b"").lower()
    if sec_fetch_site == b"cross-site":
        return False
    origin = headers.get(b"origin")
    if origin is None:
        return True
    origin_text = origin.decode("latin-1")
    if origin_text.strip().lower() == "null" and sec_fetch_site not in (b"", b"same-origin"):
        return False
    return _origin_ok(origin_text, host)


class _OwnMachineOnly:
    """ASGI middleware refusing what a stranger's page can send.

    The API carries no login: every endpoint answers whoever can reach the
    port. On loopback that is only this machine's programs -- plus any web
    page the pilot happens to open, because a browser will gladly POST or
    open a websocket at 127.0.0.1 from a page served anywhere on the
    internet. Browsers stamp those calls with the page's Origin and a
    Sec-Fetch-Site, and a script can remove neither, so a request carrying
    either that says another site sent it is refused. Everything without
    them -- the simulator's panel, the console, a script of the pilot's own
    -- is let through exactly as before.
    """

    def __init__(self, app):
        self.app = app

    async def __call__(self, scope, receive, send):
        if scope["type"] in ("http", "websocket") and not _same_machine(scope):
            if scope["type"] == "websocket":
                await send({"type": "websocket.close", "code": 1008})
            else:
                await send({
                    "type": "http.response.start", "status": 403,
                    "headers": [(b"content-type", b"text/plain")],
                })
                await send({
                    "type": "http.response.body",
                    "body": b"the MeridianATC panel only answers its own pages",
                })
            return
        await self.app(scope, receive, send)
