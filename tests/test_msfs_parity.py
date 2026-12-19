"""MSFS 2020/2024 parity tests: strict ES5/CSS compliance, WASM magic, layout.json & MeridianWasmBridge."""

from __future__ import annotations

import json
import re
from pathlib import Path

from meridianatc import msfs_panel
from meridianatc.integrations.lvars import MeridianWasmBridge
from meridianatc.sim.source import SimConnectSource

ROOT = Path(__file__).resolve().parents[1]
PKG = ROOT / "msfs" / "package"


def _strip_comments(js_text: str) -> str:
    no_block = re.sub(r"/\*.*?\*/", "", js_text, flags=re.S)
    return re.sub(r"//.*", "", no_block)


def test_panel_and_efb_js_css_are_coherent_gt_safe():
    for js_rel in (
        "html_ui/InGamePanels/WilcoATC/WilcoATC.js",
        "html_ui/efb_ui/efb_apps/MeridianATC/MeridianATC.js",
    ):
        raw = (PKG / js_rel).read_text(encoding="utf-8")
        code = _strip_comments(raw)
        assert not re.search(r"\bconst\b|\blet\b", code), f"ES6 declaration in {js_rel}"
        assert "=>" not in code, f"arrow function in {js_rel}"
        assert "`" not in code, f"template literal in {js_rel}"
        assert "fetch(" not in code, f"fetch() used instead of XMLHttpRequest in {js_rel}"

    for css_rel in (
        "html_ui/InGamePanels/WilcoATC/WilcoATC.css",
        "html_ui/efb_ui/efb_apps/MeridianATC/MeridianATC.css",
    ):
        css = (PKG / css_rel).read_text(encoding="utf-8")
        assert not re.search(r"(?<![a-z-])gap\s*:", css), f"Coherent-unsafe CSS gap: in {css_rel}"


def test_wasm_module_has_valid_magic_and_package_assets_exist():
    wasm = PKG / "modules" / "MeridianATC.wasm"
    assert wasm.is_file()
    assert wasm.read_bytes()[:4] == b"\x00asm"
    assert (PKG / "InGamePanels" / "wilcoatc.spb").is_file()
    assert (PKG / "html_ui" / "efb_ui" / "efb_apps" / "MeridianATC" / "efb_manifest.json").is_file()
    assert (PKG / "html_ui" / "efb_ui" / "efb_apps" / "MeridianATC" / "MeridianATC.js").is_file()
    assert (PKG / "html_ui" / "icons" / "toolbar" / "ICON_TOOLBAR_MERIDIANATC.svg").is_file()

    layout = json.loads((PKG / "layout.json").read_text(encoding="utf-8"))
    entries = {e["path"]: e["size"] for e in layout["content"]}
    assert "modules/MeridianATC.wasm" in entries
    assert "html_ui/efb_ui/efb_apps/MeridianATC/MeridianATC.js" in entries
    assert "html_ui/efb_ui/efb_apps/MeridianATC/MeridianATC.html" in entries
    for rel, size in entries.items():
        p = PKG / rel
        assert p.is_file(), f"missing in package: {rel}"
        assert p.stat().st_size == size, f"size mismatch for {rel}"


def test_msfs_panel_install_patches_port_and_writes_exact_layout(tmp_path):
    community = tmp_path / "Community"
    installed = msfs_panel.install(PKG, community, port=9898)
    js = (installed / "html_ui/InGamePanels/WilcoATC/WilcoATC.js").read_text(encoding="utf-8")
    efb = (installed / "html_ui/efb_ui/efb_apps/MeridianATC/MeridianATC.js").read_text(encoding="utf-8")
    assert "var PORT = 9898;" in js
    assert "var PORT = 9898;" in efb
    layout = json.loads((installed / "layout.json").read_text(encoding="utf-8"))
    for entry in layout["content"]:
        assert (installed / entry["path"]).stat().st_size == entry["size"]


def test_meridian_wasm_bridge_command_formatting_and_standby_fallback():
    assert MeridianWasmBridge.format_rpn_command("1 (>L:FOO)") == b"RPN:1 (>L:FOO)"
    assert MeridianWasmBridge.format_standby_hz_command(121805000, radio=1) == b"COM1_STBY_HZ:121805000"
    assert MeridianWasmBridge.format_standby_hz_command(118005000, radio=2) == b"COM2_STBY_HZ:118005000"

    src = SimConnectSource()
    src._connected = True
    src._freq_event_style[(1, True)] = "bcd"

    class StubWasm:
        available = True
        def __init__(self):
            self.calls = []
        def set_com_standby_hz(self, hz, radio=1):
            self.calls.append((radio, hz))
            return True

    wasm = StubWasm()
    src.set_wasm_bridge(wasm)
    # 118.005 is an 8.33 kHz channel (not 25 kHz divisible) -> BCD rejects -> WASM succeeds
    assert src.set_com(118.005, radio=1, standby=True)
    assert wasm.calls == [(1, 118005000)]
