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
    assert "modules/MeridianATCRoute.wasm" in entries
    assert "html_ui/efb_ui/efb_apps/MeridianATC/MeridianATC.js" in entries
    assert "html_ui/efb_ui/efb_apps/MeridianATC/MeridianATC.html" in entries
    for rel, size in entries.items():
        p = PKG / rel
        assert p.is_file(), f"missing in package: {rel}"
        assert p.stat().st_size == size, f"size mismatch for {rel}"


def _wasm_names(path):
    """The imported/exported names of a small WASM module, no toolchain needed."""
    data = path.read_bytes()

    def uleb(i):
        value = shift = 0
        while True:
            byte = data[i]
            i += 1
            value |= (byte & 0x7f) << shift
            if not byte & 0x80:
                return value, i
            shift += 7

    def text(i):
        count, i = uleb(i)
        return data[i:i + count].decode("utf-8", "replace"), i + count

    def limits(i):
        flags = data[i]
        i += 1
        _lo, i = uleb(i)
        if flags & 1:
            _hi, i = uleb(i)
        return i

    imports, exports = [], []
    i = 8
    while i < len(data):
        section = data[i]
        i += 1
        size, i = uleb(i)
        end = i + size
        if section == 2:
            count, j = uleb(i)
            for _ in range(count):
                _module, j = text(j)
                name, j = text(j)
                kind = data[j]
                j += 1
                if kind == 0:
                    _type, j = uleb(j)
                elif kind == 1:
                    j += 1
                    j = limits(j)
                elif kind == 2:
                    j = limits(j)
                elif kind == 3:
                    j += 2
                imports.append(name)
        elif section == 7:
            count, j = uleb(i)
            for _ in range(count):
                name, j = text(j)
                j += 1
                _index, j = uleb(j)
                exports.append(name)
        i = end
    return imports, exports


def test_planned_route_wasm_keeps_its_dispatch_and_2024_import_isolated():
    base_imports, base_exports = _wasm_names(PKG / "modules" / "MeridianATC.wasm")
    route_imports, route_exports = _wasm_names(PKG / "modules" / "MeridianATCRoute.wasm")
    assert "module_init" in route_exports
    assert "module_deinit" in route_exports
    assert "SimConnect_CallDispatch" in route_imports
    assert "fsPlannedRouteGetEfbRoute" in route_imports
    # The MSFS 2020-compatible payload must never reference the 2024-only
    # import, which is why the route reader is a second module at all.
    assert "fsPlannedRouteGetEfbRoute" not in base_imports
    assert "module_init" in base_exports
    for exports in (base_exports, route_exports):
        assert "GetSimConnectVersion" in exports
        assert "GetExtensionVersion" in exports
        assert "GetExtensionVersionBuffer" in exports


def test_package_manifest_and_layout_match_files_for_msfs_2024():
    manifest = json.loads((PKG / "manifest.json").read_text(encoding="utf-8"))
    assert manifest["package_version"] == "2.1.1"
    assert manifest["builder"] == "Microsoft Flight Simulator 2024"
    assert manifest["export_type"] == "Community"
    assert manifest["minimum_compatibility_version"]
    assert manifest["minimum_game_version"].startswith("1.8")
    layout = json.loads((PKG / "layout.json").read_text(encoding="utf-8"))
    entries = {e["path"]: e for e in layout["content"]}
    files = [p for p in PKG.rglob("*") if p.is_file()
             and p.name not in ("layout.json", "manifest.json")]
    assert set(entries) == {p.relative_to(PKG).as_posix() for p in files}
    assert manifest["total_package_size"] == str(sum(p.stat().st_size for p in files))
    for path in files:
        entry = entries[path.relative_to(PKG).as_posix()]
        assert entry["size"] == path.stat().st_size
        # The checked-in package is a source tree, not a copied install:
        # git does not preserve file mtimes, so exact layout timestamps are
        # only meaningful for the installed copy asserted below.
        assert isinstance(entry["date"], int) and entry["date"] > 0


def test_msfs_panel_install_patches_port_and_writes_exact_layout(tmp_path):
    community = tmp_path / "Community"
    installed = msfs_panel.install(PKG, community, port=9898)
    js = (installed / "html_ui/InGamePanels/WilcoATC/WilcoATC.js").read_text(encoding="utf-8")
    efb = (installed / "html_ui/efb_ui/efb_apps/MeridianATC/MeridianATC.js").read_text(encoding="utf-8")
    assert "var PORT = 9898;" in js
    assert "var PORT = 9898;" in efb
    layout = json.loads((installed / "layout.json").read_text(encoding="utf-8"))
    for entry in layout["content"]:
        installed_file = installed / entry["path"]
        assert installed_file.stat().st_size == entry["size"]
        assert entry["date"] == installed_file.stat().st_mtime_ns // 100 + 116_444_736_000_000_000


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
