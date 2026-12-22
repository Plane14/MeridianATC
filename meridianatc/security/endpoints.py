"""Credential-bearing requests pinned to each provider's official endpoint.

A port of StormATC's ``ProviderEndpointPolicy``. Provider URLs may remain
configurable for diagnostics, but a settings file, an environment variable
or a command-line argument must never be able to redirect an API key to
another host. Every client checks this immediately before attaching a key,
and redirect-following is disabled on credentialed requests.
"""

from __future__ import annotations

from urllib.parse import urlsplit

#: provider name -> (scheme, host, path prefix)
PROVIDERS: dict[str, tuple[str, str, str]] = {
    "openrouter": ("https", "openrouter.ai", "/api/v1"),
    "openai": ("https", "api.openai.com", "/v1"),
    "groq": ("https", "api.groq.com", "/openai/v1"),
    "deepseek": ("https", "api.deepseek.com", "/"),
    "anthropic": ("https", "api.anthropic.com", "/"),
    "deepgram": ("https", "api.deepgram.com", "/"),
    "deepgram_stream": ("wss", "api.deepgram.com", "/v1/listen"),
    "simbrief": ("https", "www.simbrief.com", "/api/xml.fetcher.php"),
}


def is_allowed(provider: str, url: str | None) -> bool:
    """True only when ``url`` is that provider's official endpoint.

    Strictly: the right scheme, the right host, the right path, no embedded
    credentials, no query, no fragment, and the default port -- anything else
    would be a way to steer a key somewhere it was never meant to go.
    """
    spec = PROVIDERS.get(provider)
    if spec is None or not url:
        return False
    scheme, host, path = spec
    cleaned = url.strip()
    try:
        uri = urlsplit(cleaned)
        port = uri.port
    except ValueError:
        return False
    if (uri.scheme.lower() != scheme
            or uri.hostname is None
            or uri.hostname.lower() != host
            or "@" in uri.netloc
            or uri.username or uri.password
            or uri.query or uri.fragment
            or "\\" in uri.path):
        return False
    if port is not None and port != (443 if scheme in ("https", "wss") else 80):
        return False
    raw_path = uri.path.lower()
    if "%2e" in raw_path or "%2f" in raw_path or "%5c" in raw_path:
        return False
    segments = [seg for seg in raw_path.split("/") if seg]
    if any(seg in (".", "..") for seg in segments):
        return False
    # The path must be under the pinned prefix on a boundary, so
    # /api/v1beta does not pass for /api/v1.
    pinned = path.rstrip("/").lower()
    actual = raw_path.rstrip("/")
    return actual == pinned or actual.startswith(pinned + "/")


def allowed_url(provider: str, url: str | None) -> str | None:
    """The URL if it passes :func:`is_allowed`, else ``None``."""
    return url.strip() if url and is_allowed(provider, url) else None
