"""Guest-only supervisor. Each connection owns a fresh official Arm process tree."""

import os
from pathlib import Path
import signal
import socket
import subprocess

from mros_io import PORT, read_exact, require_sandbox


def episode(sock):
    for marker in ("hil-states", "hil-active", "hil-ready"):
        (Path("/tmp") / marker).unlink(missing_ok=True)
    fd = sock.fileno()
    session = os.urandom(16).hex()
    print("LAB starting episode", session)
    # The socket is already connected. Only the new gateway can receive motor
    # frames. The parent doesn't accept another episode until teardown finishes.
    proc = subprocess.Popen(
        ["sh", "/test/trial.sh"], pass_fds=(fd,), start_new_session=True,
        env=dict(os.environ, HIL_SESSION=session, HIL_SOCKET=str(fd)),
    )
    try:
        return proc.wait()
    finally:
        # A Move service subprocess may still be planning. Include it, the
        # controllerloader and the agent in the same disposable process group.
        try:
            os.killpg(proc.pid, signal.SIGKILL)
        except ProcessLookupError:
            pass


def main():
    require_sandbox()
    with socket.create_server(("0.0.0.0", PORT), backlog=1) as server:
        print("LAB awaiting simulation (pool)")
        while True:
            sock, _ = server.accept()
            with sock:
                sock.settimeout(5)
                try:
                    op = read_exact(sock, 4)
                except (EOFError, OSError):
                    continue
                if op == b"END1":
                    return 0
                if op == b"RUN1":
                    sock.settimeout(None)
                    status = episode(sock)
                    print("LAB episode ended", status)
                    if status:
                        return status


if __name__ == "__main__":
    raise SystemExit(main())
