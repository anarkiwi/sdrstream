"""gr-osmosdr's rtl_tcp source reading an sdrstream rtl_tcp stream of the
sdrstream_sim radio, and retuning the radio through it."""

import os
import shutil
import subprocess
import time

import numpy as np
import osmosdr
import pytest
import yaml
from gnuradio import blocks, gr

SDRSTREAMD = os.environ.get("SDRSTREAMD") or shutil.which("sdrstreamd")
SDRSTREAMCTL = os.environ.get("SDRSTREAMCTL") or shutil.which("sdrstreamctl")

RATE = 1e6
TONE = 100e3
TUNED = 433.92e6
ITEMS = 1 << 16

SETUP = """
- radio_open:
    radio_id: r
    driver_args: driver=sdrstream_sim,serial=osmosdr-interop
    lifetime: PERSISTENT
    channels: [{channel: 0, freq: 100e6, rate: 1e6}]
- stream_create:
    stream_id: rtl
    radio_id: r
    lifetime: PERSISTENT
    rtltcp: {listen: '127.0.0.1:0', allow_control: true}
- stream_start: {stream_id: rtl}
"""


def ctl(server, yaml_text):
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


@pytest.fixture(name="server")
def fixture_server(tmp_path):
    """An sdrstreamd on a Unix socket; its address for sdrstreamctl."""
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


def rtl_port(server):
    """Open the sim radio with a started rtl_tcp stream; its port."""
    replies = ctl(server, SETUP)
    endpoint = replies[1]["stream_create"]["endpoints"][0]
    assert endpoint.startswith("tcp://127.0.0.1:"), endpoint
    return int(endpoint.rsplit(":", 1)[1])


def centre_freq(server):
    """The radio's receive channel 0 centre frequency."""
    info = ctl(server, "radio_info: {radio_id: r}")[0]["radio_info"]
    for state in info["state"]:
        if state.get("channel", 0) == 0 and state.get("direction") == "RX":
            return float(state["freq"])
    raise AssertionError(f"no receive channel 0 in {info}")


def peak_hz(samples):
    """The frequency of the strongest spectral line of complex samples."""
    spectrum = np.abs(np.fft.fftshift(np.fft.fft(samples)))
    freqs = np.fft.fftshift(np.fft.fftfreq(len(samples), 1 / RATE))
    return freqs[int(np.argmax(spectrum))]


def test_samples_and_retune(server):
    """Samples of the sim's tone arrive and set_center_freq reaches the
    radio."""
    port = rtl_port(server)
    tb = gr.top_block()
    src = osmosdr.source(f"rtl_tcp=127.0.0.1:{port}")
    src.set_sample_rate(RATE)
    src.set_center_freq(TUNED)
    head = blocks.head(gr.sizeof_gr_complex, ITEMS)
    sink = blocks.vector_sink_c()
    tb.connect(src, head, sink)
    tb.run()

    samples = np.asarray(sink.data(), dtype=np.complex64)
    assert len(samples) == ITEMS
    tail = samples[-4096:]
    assert np.mean(np.abs(tail) ** 2) > 0.1
    assert abs(peak_hz(tail) - TONE) < 2 * RATE / len(tail)

    deadline = time.monotonic() + 10
    while centre_freq(server) != TUNED and time.monotonic() < deadline:
        time.sleep(0.1)
    assert centre_freq(server) == TUNED
