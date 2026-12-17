"""gr-osmosdr's rtl_tcp source reading an sdrstream rtl_tcp stream of the
sdrstream_sim radio, and retuning the radio through it."""

import time

import numpy as np
import osmosdr
import pytest
from gnuradio import blocks, gr

from grcompat import ctl_call, sdrstreamd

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


@pytest.fixture(name="server")
def fixture_server(tmp_path):
    """An sdrstreamd on a Unix socket; its address for sdrstreamctl."""
    yield from sdrstreamd(tmp_path)


def rtl_port(server):
    """Open the sim radio with a started rtl_tcp stream; its port."""
    replies = ctl_call(server, SETUP)
    endpoint = replies[1]["stream_create"]["endpoints"][0]
    assert endpoint.startswith("tcp://127.0.0.1:"), endpoint
    return int(endpoint.rsplit(":", 1)[1])


def centre_freq(server):
    """The radio's receive channel 0 centre frequency."""
    info = ctl_call(server, "radio_info: {radio_id: r}")[0]["radio_info"]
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
