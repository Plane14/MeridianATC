"""Phase 4 regression tests for LLM understanding, rendering, providers, and voice fallback."""

from __future__ import annotations

from types import SimpleNamespace
from unittest.mock import Mock


def test_understanding_preserves_llm_values_with_rule_precedence():
    from meridianatc.atc.intents import Intent, IntentParser, ParsedIntent
    from meridianatc.llm.base import LLMResult
    from meridianatc.llm.understanding import Understanding

    parser = Mock(spec=IntentParser)
    parser.parse.return_value = ParsedIntent(
        intent=Intent.UNKNOWN,
        normalized="request altitude 12000",
        values={"runway": "22R"},
        callsign_matched=True,
        station_addressed=True,
    )
    provider = SimpleNamespace(
        available=lambda: True,
        name="fake",
        classify=lambda prompt, system: "",
    )
    u = Understanding(parser=parser, provider=provider, min_confidence=0.5)
    u._ask_model = lambda text, ctx: LLMResult(
        intent=Intent.REQUEST_CLIMB,
        confidence=0.92,
        values={"altitude_ft": 12000, "heading": 270, "runway": "04L", "fix": "CAMRN"},
    )
    res = u.parse("climb to 12000 direct CAMRN heading 270 runway 22R")
    assert res.understood
    assert res.values["altitude_ft"] == 12000
    assert res.values["heading"] == 270
    assert res.values["fix"] == "CAMRN"
    # Rule-extracted runway takes precedence over LLM extraction
    assert res.values["runway"] == "22R"


def test_rendering_facts_tolerates_sentence_initial_words_and_blocks_safety_verbs():
    from meridianatc.llm.rendering import PhrasingRenderer, _facts

    facts = _facts("Good morning, Speedbird 123, maintain 8000.")
    assert "GOOD" not in facts
    assert "SPEEDBIRD" in facts and "123" in facts and "8000" in facts

    provider = SimpleNamespace(
        complete=lambda approved, sys: "Speedbird 123, good morning, maintain 8000."
    )
    r = PhrasingRenderer(provider)
    assert r.render("Good morning, Speedbird 123, maintain 8000.") == "Speedbird 123, good morning, maintain 8000."

    # Safety-critical operational word ("direct") cannot be dropped
    bad = SimpleNamespace(complete=lambda approved, sys: "Speedbird 123, CAMRN.")
    assert PhrasingRenderer(bad).render("Speedbird 123, direct CAMRN.") == "Speedbird 123, direct CAMRN."


def test_providers_defaults_and_ollama_think_disabled(monkeypatch):
    from meridianatc.llm.providers import AnthropicProvider, OllamaProvider

    assert AnthropicProvider().model == "claude-sonnet-4-5"

    seen = {}

    def fake_post(url, json, timeout, **_kwargs):
        seen["json"] = json
        return SimpleNamespace(raise_for_status=lambda: None, json=lambda: {"message": {"content": "ok"}})

    monkeypatch.setattr("meridianatc.llm.providers.requests.post", fake_post)
    OllamaProvider(model="qwen3:4b").complete("hi", "sys")
    assert seen["json"]["think"] is False

    seen.clear()
    OllamaProvider(model="llama3.2:3b").complete("hi", "sys")
    assert "think" not in seen["json"]


def test_decisions_bounded_executor_and_voices_missing_warm():
    from meridianatc.audio.voices import VoicesMissing
    from meridianatc.engine.handoff_cpdlc import HandoffCpdlcMixin
    from meridianatc.llm.decisions import Decisions

    dec = Decisions(SimpleNamespace(available=lambda: True, complete=lambda *a: '{"choice": 1}'))
    assert dec.pick("test", "choose", ["a", "b"], wait_s=1.0) == 0
    dec.close()
    assert dec._pool is None

    events = []
    eng = SimpleNamespace(
        recognizer=SimpleNamespace(warm=lambda: None),
        synth=SimpleNamespace(
            registry=SimpleNamespace(hq_missing=lambda: False),
            warm=lambda piper=False: (_ for _ in ()).throw(VoicesMissing("voices")),
        ),
        config=SimpleNamespace(voice=SimpleNamespace(preload=False)),
        voices_missing=False,
        _voices_reported=False,
        emit=lambda kind, text, **kw: events.append((kind, text, kw)),
    )
    HandoffCpdlcMixin.warm(eng)
    assert eng.voices_missing is True
    assert any(k == "warn" and kw.get("key") == "log.voices_missing" for k, _, kw in events)


def test_warm_does_not_load_speech_recognition_when_ptt_is_disabled():
    from meridianatc.engine.handoff_cpdlc import HandoffCpdlcMixin

    recognizer = SimpleNamespace(warm=Mock())
    synth = SimpleNamespace(
        registry=SimpleNamespace(hq_missing=lambda: False),
        warm=lambda piper=False: None,
    )
    eng = SimpleNamespace(
        recognizer=recognizer,
        synth=synth,
        config=SimpleNamespace(
            voice=SimpleNamespace(preload=False),
            ptt=SimpleNamespace(mode="none"),
        ),
        voices_missing=False,
        _voices_reported=False,
        emit=lambda kind, text, **kw: None,
    )

    HandoffCpdlcMixin.warm(eng)

    recognizer.warm.assert_not_called()
    assert eng.voices_missing is False
