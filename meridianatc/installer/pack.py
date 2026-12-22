"""The payload the installer carries: the built program folder, as a zip.

    python -m meridianatc.installer.pack dist\\MeridianATC build\\setup-payload\\MeridianATC.zip

Made here rather than with ``Compress-Archive`` because what goes in is
chosen: only what a release ships. A ``dist`` folder that has been run
has grown logs, a config and maybe voices, and those are one developer's,
not every pilot's. Names are written with forward slashes, as the format
says, whatever the machine.
"""

from __future__ import annotations

import sys
import zipfile
from pathlib import Path

#: What a run of the program adds beside it, never shipped.
LEFT_OUT = {
    "logs", "updates", "airports", "announcements", "checklists",
    "config.yaml", "config.local.yaml", ".write-test", "uninstall.ps1",
    "secrets.dat", "history.db", "history.db-wal", "history.db-shm",
    "msfs-panel-installed.txt", "xplane-plugin-installed.txt",
}


def wanted(rel: Path) -> bool:
    parts = rel.parts
    first = parts[0]
    if first in LEFT_OUT or first.startswith("_internal.old-"):
        return False
    name = rel.name
    if name.endswith((".new", ".part")):
        return False
    # Under data/ only the navigation data ships (excluding CC BY-NC-SA
    # vatglasses); voices and models are downloaded on first run.
    if first == "data":
        if len(parts) < 2 or parts[1] != "navdata":
            return False
        if len(parts) >= 3 and parts[2].lower() == "vatglasses":
            return False
    return True


def pack(folder: Path, out: Path) -> int:
    folder = Path(folder)
    if not (folder / "MeridianATC.exe").is_file():
        raise SystemExit(f"{folder} has no MeridianATC.exe: build it first")
    out.parent.mkdir(parents=True, exist_ok=True)
    count = 0
    with zipfile.ZipFile(
        out, "w", zipfile.ZIP_DEFLATED, compresslevel=6, allowZip64=True
    ) as zf:
        for path in sorted(folder.rglob("*")):
            if path.is_symlink():
                continue
            rel = path.relative_to(folder)
            if not path.is_file() or not wanted(rel):
                continue
            zf.write(path, f"{folder.name}/{rel.as_posix()}")
            count += 1
    return count


if __name__ == "__main__":
    if len(sys.argv) != 3:
        raise SystemExit(__doc__)
    n = pack(Path(sys.argv[1]), Path(sys.argv[2]))
    print(f"{n} files in {sys.argv[2]}")
