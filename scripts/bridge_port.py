"""Recover an orphan of this checkout's ROS bridge. Leave every other listener alone."""

import argparse
import errno
import os
from pathlib import Path
import re
import signal
import socket
import subprocess
import time


def _free(port):
    with socket.socket() as sock:
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        try:
            sock.bind(("127.0.0.1", port))
            sock.listen(1)
        except OSError as exc:
            if exc.errno == errno.EADDRINUSE:
                return False
            raise
        return True


def _output(*cmd):
    return subprocess.run(cmd, capture_output=True, text=True, timeout=3, check=True).stdout.strip()


def _orphan(port, bridge_dir):
    """Identify one same-user listener by port, invocation, working directory and parentage."""
    pid = int(_output("lsof", "-nP", "-a", "-tiTCP:" + str(port), "-sTCP:LISTEN"))
    cwd = _output("lsof", "-a", "-p", str(pid), "-d", "cwd", "-Fn").splitlines()
    if "n" + str(bridge_dir.resolve()) not in cwd:
        return None
    proc = _output("ps", "-ww", "-o", "uid=,ppid=,command=", "-p", str(pid)).split(maxsplit=2)
    suffix = f" -m uvicorn bridge:app --host 127.0.0.1 --port {port} --log-level warning"
    if len(proc) != 3 or int(proc[0]) != os.getuid() or not proc[2].endswith(suffix):
        return None
    executable = Path(proc[2][:-len(suffix)])
    image = Path(_output("ps", "-o", "comm=", "-p", str(pid)))
    python = re.compile(r"[Pp]ython(?:\d+(?:\.\d+)*)?")
    if not python.fullmatch(executable.name) or not python.fullmatch(image.name):
        return None
    if executable.parent != Path(".") and not executable.is_file():
        return None
    parent = int(proc[1])
    # The supervisor starts micromamba in its own process group. A surviving
    # wrapper can be the orphan even though the Python server is its child.
    while parent > 1:
        info = _output("ps", "-ww", "-o", "ppid=,comm=", "-p", str(parent)).split(maxsplit=1)
        if len(info) != 2 or Path(info[1]).name not in ("micromamba", "bash", "sh"):
            return None
        if int(info[0]) == 1 and Path(info[1]).name != "micromamba":
            return None
        # An interactive shell attached to a terminal is a live owner.
        if _output("ps", "-o", "tty=", "-p", str(parent)) not in ("??", "?"):
            return None
        parent = int(info[0])
    return pid


def release_bridge_port(port, bridge_dir):
    if not 1 <= port <= 65535:
        raise ValueError("Bridge port must be between 1 and 65535.")
    if _free(port):
        return
    why = f"Bridge port {port} is occupied. Stop its owner or choose another port."
    try:
        pid = _orphan(port, bridge_dir)
        for sig in (signal.SIGTERM, signal.SIGKILL):
            if pid is None or _orphan(port, bridge_dir) != pid:
                break
            os.kill(pid, sig)
            deadline = time.monotonic() + 2
            while time.monotonic() < deadline:
                if _free(port):
                    return
                time.sleep(0.05)
    except (OSError, ValueError, subprocess.SubprocessError):
        pass
    if not _free(port):
        raise RuntimeError(why)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("port", type=int)
    args = parser.parse_args()
    try:
        release_bridge_port(args.port, Path(__file__).resolve().parents[1] / "ros-noetic")
    except (OSError, RuntimeError, ValueError) as exc:
        parser.exit(1, f"{exc}\n")
