"""Boot-time chain recovery for the X-Plane validation VM.

Started by Task Scheduler at boot: waits for the desktop to settle,
launches X-Plane, waits for its web API, then starts the MeridianATC
backend and the stock-aircraft matrix. Every step is idempotent -- if
the process is already running it is left alone. Logs to
logs-xplane-matrix/autostart.log.
"""
import subprocess
import sys
import time
import urllib.request
from pathlib import Path

ROOT = Path(r"C:\Users\Administrator\repos\MeridianATC")
LOGDIR = ROOT / "logs-xplane-matrix"
LOGDIR.mkdir(exist_ok=True)
LOG = LOGDIR / "autostart.log"


def say(msg: str) -> None:
    line = f"{time.strftime('%Y-%m-%dT%H:%M:%S')} {msg}"
    print(line, flush=True)
    with open(LOG, "a", encoding="utf-8") as fh:
        fh.write(line + "\n")


def http_ok(url: str, timeout: float = 3.0) -> bool:
    try:
        with urllib.request.urlopen(url, timeout=timeout) as resp:
            return resp.status == 200
    except Exception:
        return False


def running(name: str) -> bool:
    out = subprocess.run(
        ["powershell", "-c",
         f"(Get-Process -Name '{name}' -ErrorAction SilentlyContinue)"
         " is not $null"],
        capture_output=True, text=True, timeout=15)
    return "True" in out.stdout


def matrix_running() -> bool:
    # Counting python processes miscounts: this very script is one, so
    # autostart + backend already reads as "matrix running" while no
    # matrix exists. Only the matrix's own command line is proof.
    out = subprocess.run(
        ["powershell", "-c",
         "(Get-CimInstance Win32_Process | Where-Object "
         "{$_.CommandLine -like '*xplane_stock_matrix*'}).Count"],
        capture_output=True, text=True, timeout=20)
    try:
        return int(out.stdout.strip() or 0) > 0
    except ValueError:
        return False


def main() -> None:
    say("autostart: boot recovery beginning")
    # Let the shell and driver stack settle before the GPU workload.
    time.sleep(45)

    if not running("X-Plane"):
        say("autostart: launching X-Plane")
        # Inherit the full logon environment: a scrubbed one (no
        # SYSTEMROOT, no USERPROFILE) is what the first boot recovery
        # launched the sim into, and it never came up.
        subprocess.Popen(
            ["cmd.exe", "/c", "start", "",
             r"C:\X-Plane 12\X-Plane.exe", "--web_server_port=8086"],
            shell=False)
    else:
        say("autostart: X-Plane already running")

    # The unclean shutdown that caused the reboot also trips X-Plane's
    # safe-mode prompt on the next start, and the sim waits behind it
    # forever. The dialog is rendered in X-Plane's own window at a fixed
    # position, so the answer is a pair of clicks where "No Thanks" sits
    # -- once to focus, once to press -- harmless when no prompt is up.
    def dismiss_safe_mode() -> None:
        try:
            import ctypes
            user32 = ctypes.windll.user32
            width = user32.GetSystemMetrics(0)
            height = user32.GetSystemMetrics(1)
            bx = int(width * 627.0 / 1024.0)
            by = int(height * 510.0 / 768.0)
            for _ in range(2):
                user32.SetCursorPos(bx, by)
                time.sleep(0.3)
                user32.mouse_event(0x0002, 0, 0, 0, 0)  # down
                time.sleep(0.1)
                user32.mouse_event(0x0004, 0, 0, 0, 0)  # up
                time.sleep(1.0)
        except Exception as exc:  # noqa: BLE001
            say(f"autostart: safe-mode dismissal failed: {exc}")

    time.sleep(75)
    dismiss_safe_mode()
    say("autostart: safe-mode prompt dismissed if present")

    # The sim reads scenery for minutes on a cold boot; wait it out.
    deadline = time.time() + 900
    while time.time() < deadline:
        # The filtered-dataref probe was a 404 forever -- the dataref
        # name does not exist in this build -- and the wait burned its
        # whole fifteen minutes every single boot. The bare collection
        # endpoint is the health signal: it only answers once the web
        # server is actually serving.
        if http_ok("http://127.0.0.1:8086/api/v3/datarefs"):
            break
        time.sleep(15)
    say("autostart: X-Plane web api up (or timed out waiting)")

    if not http_ok("http://127.0.0.1:8787/api/state"):
        say("autostart: starting backend")
        out = open(LOGDIR / "backend.out", "w", encoding="utf-8")
        subprocess.Popen(
            [sys.executable, "-u", "-m", "meridianatc", "--config",
             "config.xplane-matrix.yaml", "gui", "--port", "8787",
             "--no-browser"],
            cwd=str(ROOT), stdout=out, stderr=subprocess.STDOUT,
            creationflags=subprocess.CREATE_NEW_PROCESS_GROUP)
    else:
        say("autostart: backend already answering")

    deadline = time.time() + 300
    while time.time() < deadline:
        if http_ok("http://127.0.0.1:8787/api/state"):
            break
        time.sleep(10)

    if not matrix_running():
        say("autostart: starting matrix")
        out = open(LOGDIR / "matrix.out", "a", encoding="utf-8")
        subprocess.Popen(
            [sys.executable, "-u", "tools/xplane_stock_matrix.py"],
            cwd=str(ROOT), stdout=out, stderr=subprocess.STDOUT,
            creationflags=subprocess.CREATE_NEW_PROCESS_GROUP)
    else:
        say("autostart: matrix already running")
    say("autostart: recovery done")


if __name__ == "__main__":
    main()
