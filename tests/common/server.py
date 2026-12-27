"""Starting sdrstreamd for the Python tests."""

import os
import shutil
import socket
import subprocess
import time

SDRSTREAMD = os.environ.get("SDRSTREAMD") or shutil.which("sdrstreamd")


def free_port():
    """A TCP port nothing is listening on."""
    with socket.socket() as sock:
        sock.bind(("127.0.0.1", 0))
        return sock.getsockname()[1]


def start_server(sock, tcp=None):
    """sdrstreamd on a Unix socket, and on TCP when given, once it is listening."""
    assert SDRSTREAMD, "sdrstreamd not found"
    listen = ["--listen", tcp] if tcp else []
    # pylint: disable-next=consider-using-with
    proc = subprocess.Popen(
        [SDRSTREAMD, "--unix", str(sock), *listen, "--status-interval", "0"],
        stdout=subprocess.DEVNULL,
        stderr=subprocess.DEVNULL,
    )
    deadline = time.monotonic() + 20
    while not sock.exists() and time.monotonic() < deadline:
        assert proc.poll() is None, "sdrstreamd exited"
        time.sleep(0.05)
    assert sock.exists(), "sdrstreamd did not start"
    return proc


def stop_server(proc):
    """Stop sdrstreamd."""
    proc.terminate()
    proc.wait(timeout=30)
