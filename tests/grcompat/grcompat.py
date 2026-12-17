"""Shared helpers for the GNU Radio compatibility tests."""

import json
import os
import shutil
import subprocess
import time

import numpy as np
import pmt
import yaml
from gnuradio import blocks, gr

ZMQTOOL = os.environ.get("SDRSTREAM_ZMQTOOL") or shutil.which("sdrstream-zmqtool")
SDRSTREAMD = os.environ.get("SDRSTREAMD") or shutil.which("sdrstreamd")
SDRSTREAMCTL = os.environ.get("SDRSTREAMCTL") or shutil.which("sdrstreamctl")

# Per format: numpy scalar dtype, GNU Radio scalar size and vector sink.
FORMATS = {
    "cf32": (np.float32, gr.sizeof_float, None),
    "cs16": (np.int16, gr.sizeof_short, blocks.vector_sink_s),
    "cs8": (np.int8, gr.sizeof_char, blocks.vector_sink_b),
    "cu8": (np.uint8, gr.sizeof_char, blocks.vector_sink_b),
}


def item_size(fmt):
    """Bytes per complex sample."""
    return 2 * FORMATS[fmt][1]


def pattern(fmt, first, n):
    """The interleaved scalars of sdrstream-zmqtool's test pattern."""
    k = np.arange(first, first + n, dtype=np.int64)
    out = np.empty(2 * n, dtype=FORMATS[fmt][0])
    if fmt == "cf32":
        out[0::2] = k
        out[1::2] = -k
    elif fmt == "cu8":
        out[0::2] = k & 0xFF
        out[1::2] = 255 - (k & 0xFF)
    else:
        mask = 0x7FFF if fmt == "cs16" else 0x7F
        out[0::2] = k & mask
        out[1::2] = -(k & mask)
    return out


def sink_for(fmt):
    """A vector sink taking whole complex samples of a format."""
    if fmt == "cf32":
        return blocks.vector_sink_c()
    return FORMATS[fmt][2](2)


def sink_scalars(fmt, sink):
    """A vector sink's samples as interleaved scalars."""
    if fmt == "cf32":
        return np.asarray(sink.data(), dtype=np.complex64).view(np.float32)
    return np.asarray(sink.data()).astype(FORMATS[fmt][0])


def tag(offset, key, value):
    """A GNU Radio stream tag."""
    return gr.python_to_tag((offset, pmt.intern(key), value, pmt.PMT_F))


def typed(type_name, value=None):
    """A value as sdrstream-zmqtool prints it."""
    if type_name == "null":
        return {"type": "null"}
    return {"type": type_name, "value": value}


def time_typed(secs, frac):
    """An rx_time tuple as sdrstream-zmqtool prints it."""
    return typed("tuple", [typed("uint64", secs), typed("double", frac)])


def start_tool(*args):
    """Start sdrstream-zmqtool."""
    assert ZMQTOOL, "sdrstream-zmqtool not found"
    # pylint: disable-next=consider-using-with
    return subprocess.Popen(
        [ZMQTOOL, *args], stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True
    )


def finish_tool(proc, timeout=30):
    """Wait for sdrstream-zmqtool to exit successfully; the JSON lines it
    printed and its stderr."""
    out, err = proc.communicate(timeout=timeout)
    assert proc.returncode == 0, err
    return [json.loads(line) for line in out.splitlines()], err


def run_until(tb, done, timeout=20.0, started=None):
    """Run a flowgraph until done() or the timeout, calling started() once
    it is running."""
    tb.start()
    deadline = time.monotonic() + timeout
    try:
        if started:
            started()
        while not done() and time.monotonic() < deadline:
            time.sleep(0.02)
    finally:
        tb.stop()
        tb.wait()
    return done()


def ctl_call(server, yaml_text):
    """Send requests with sdrstreamctl call; the replies."""
    assert SDRSTREAMCTL, "sdrstreamctl not found"
    proc = subprocess.run(
        [SDRSTREAMCTL, "-s", server, "call", "--timeout", "30", "-"],
        input=yaml_text,
        capture_output=True,
        text=True,
        timeout=60,
        check=False,
    )
    assert proc.returncode == 0, proc.stdout + proc.stderr
    return [doc for doc in yaml.safe_load_all(proc.stdout) if doc]


def sdrstreamd(tmp_path):
    """Run an sdrstreamd on a Unix socket in tmp_path, yielding its address
    for sdrstreamctl; for a pytest fixture."""
    assert SDRSTREAMD, "sdrstreamd not found"
    sock = tmp_path / "sdrstream.sock"
    # pylint: disable-next=consider-using-with
    proc = subprocess.Popen(
        [SDRSTREAMD, "--unix", str(sock), "--status-interval", "0"],
        stdout=subprocess.DEVNULL,
        stderr=subprocess.DEVNULL,
    )
    deadline = time.monotonic() + 20
    while not sock.exists() and time.monotonic() < deadline:
        assert proc.poll() is None, "sdrstreamd exited"
        time.sleep(0.05)
    assert sock.exists(), "sdrstreamd did not start"
    yield f"unix:{sock}"
    proc.terminate()
    proc.wait(timeout=30)
