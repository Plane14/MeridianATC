"""Last-line defence against credential-shaped text reaching a log or export.

A port of StormATC's ``SensitiveDataRedactor``, plus a ``logging.Filter``
that applies it to every record's message and arguments before a handler
writes them.
"""

from __future__ import annotations

import contextlib
import logging
import re

REPLACEMENT = "[REDACTED]"

_AUTH_HEADER = re.compile(
    r"([\"']?\bauthorization[\"']?\s*[:=]\s*[\"']?(?:bearer|basic|token)\s+)[^\s,;\"']+",
    re.IGNORECASE)
_AUTH_VALUE = re.compile(
    r"([\"']?\bauthorization[\"']?\s*[:=]\s*[\"']?)"
    r"(?!\[REDACTED\])([^\"'\s,;\r\n]+)([\"']?)",
    re.IGNORECASE)
_CREDENTIAL_NAME = re.compile(
    r"api[_-]?key|deepgram[_-]?key|openai[_-]?key|anthropic[_-]?key|"
    r"groq[_-]?key|deepseek[_-]?key|secret[_-]?key|private[_-]?key|"
    r"(?:access|refresh|id|auth|session)[_-]?token|token|password|passwd|"
    r"secret|client[_-]?secret|authorization|credential", re.IGNORECASE)
_CREDENTIAL_FIELD = re.compile(
    r"([\"']?[A-Za-z0-9_.-]*(?:api[_-]?key|deepgram[_-]?key|openai[_-]?key|"
    r"anthropic[_-]?key|groq[_-]?key|deepseek[_-]?key|secret[_-]?key|"
    r"access[_-]?token|auth[_-]?token|refresh[_-]?token|id[_-]?token|"
    r"session[_-]?token|private[_-]?key|secret|password|credential|x-api-key|"
    r"\btoken|set-cookie|\bcookie)[\"']?"
    r"\s*[:=]\s*[\"']?)((?:(?:bearer|basic|token)\s+)?[^\"'\s,\r\n]+)([\"']?)",
    re.IGNORECASE)
_PROVIDER_KEY = re.compile(r"\b(?:sk-or-v1-|sk-|gsk-)[A-Za-z0-9_-]{12,}\b")


def is_credential_key(key: object) -> bool:
    """Whether a field name, on its own, identifies a credential value."""
    return bool(_CREDENTIAL_NAME.fullmatch(str(key).strip()))


def redact(value: str | None) -> str:
    """Mask authorization headers, api-key fields and known key prefixes."""
    if not value:
        return value or ""
    if not isinstance(value, str):
        value = str(value)
    redacted = _AUTH_HEADER.sub(lambda m: m.group(1) + REPLACEMENT, value)
    redacted = _AUTH_VALUE.sub(
        lambda m: m.group(1) + REPLACEMENT + m.group(3), redacted)
    redacted = _CREDENTIAL_FIELD.sub(
        lambda m: m.group(1) + REPLACEMENT + m.group(3), redacted)
    return _PROVIDER_KEY.sub(REPLACEMENT, redacted)


def _scrub(obj):
    if isinstance(obj, str):
        return redact(obj)
    if isinstance(obj, (tuple, list)):
        return type(obj)(_scrub(o) for o in obj)
    if isinstance(obj, dict):
        return {k: REPLACEMENT if is_credential_key(k) else _scrub(v)
                for k, v in obj.items()}
    return obj


class RedactingFilter(logging.Filter):
    """Applies :func:`redact` to a record's formatted message and args."""

    def filter(self, record: logging.LogRecord) -> bool:
        try:
            rendered = record.getMessage()
            redacted = redact(rendered)
            if redacted != rendered:
                record.msg = redacted
                record.args = None
        except Exception:
            if record.args:
                record.args = _scrub(record.args)
            elif isinstance(record.msg, str):
                record.msg = redact(record.msg)
        if record.exc_info and not record.exc_text:
            with contextlib.suppress(Exception):
                record.exc_text = redact(
                    logging.Formatter().formatException(record.exc_info))
        if record.exc_text:
            record.exc_text = redact(record.exc_text)
        if record.stack_info:
            record.stack_info = redact(record.stack_info)
        return True
