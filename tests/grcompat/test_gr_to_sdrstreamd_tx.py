"""A GNU Radio flowgraph transmitting tagged bursts through an sdrstreamd
transmit stream to the sdrstream_sim radio, as it would to gr-uhd's
usrp_sink."""

import time

import numpy as np
import pmt
import pytest
from gnuradio import blocks, gr
from gnuradio import zeromq as grzmq

from grcompat import ctl_call, sdrstreamd, tag

N = 30000
# The second burst's first sample.
SPLIT = 12000


@pytest.fixture(name="server")
def fixture_server(tmp_path):
    """An sdrstreamd on a Unix socket; its address for sdrstreamctl."""
    yield from sdrstreamd(tmp_path)


def setup(server, capture):
    """Open the sim radio with a started transmit stream; its endpoint."""
    replies = ctl_call(
        server,
        f"""
- radio_open:
    radio_id: r
    driver_args: driver=sdrstream_sim,serial=gr-tx,tx_buffer=400000
    lifetime: PERSISTENT
    format: CF32
    settings: {{tx_capture_path: '{capture}'}}
    channels: [{{channel: 0, direction: TX, freq: 915e6, rate: 1e6}}]
- stream_create:
    stream_id: tx
    radio_id: r
    direction: TX
    wire_format: CF32
    lifetime: PERSISTENT
    zmq: {{socket: PULL, endpoints: ['tcp://127.0.0.1:0'], tags: true}}
- stream_start: {{stream_id: tx}}
""",
    )
    return replies[1]["stream_create"]["endpoints"][0]


def device_now(server):
    """The radio's device time, ns."""
    reply = ctl_call(server, "get_time: {radio_id: r}")[0]
    return int(reply["time"]["device_time_ns"])


def setting(server, name):
    """A driver setting of the radio."""
    reply = ctl_call(
        server,
        f"driver_access: {{radio_id: r, kind: SETTING, op: GET, name: {name}}}",
    )[0]
    return reply["driver_access"].get("value", {}).get("s", "")


def tx_time(ns):
    """A tx_time tag value: (whole seconds, fractional seconds)."""
    return pmt.make_tuple(
        pmt.from_uint64(ns // 1_000_000_000),
        pmt.from_double((ns % 1_000_000_000) / 1e9),
    )


def test_tagged_bursts_reach_the_radio_at_their_times(server, tmp_path):
    """Two bursts, each with tx_sob, tx_time and tx_eob, are transmitted
    sample for sample, each starting at its tagged device time."""
    capture = tmp_path / "capture"
    endpoint = setup(server, capture)
    rng = np.random.default_rng(1)
    data = (rng.uniform(-0.9, 0.9, N) + 1j * rng.uniform(-0.9, 0.9, N)).astype(
        np.complex64
    )
    # Whole microseconds land on sample times at 1 MHz.
    first = (device_now(server) // 1000 + 1_000_000) * 1000
    second = first + 100_000_000
    tags = [
        tag(0, "tx_sob", pmt.PMT_T),
        tag(0, "tx_time", tx_time(first)),
        tag(SPLIT - 1, "tx_eob", pmt.PMT_T),
        tag(SPLIT, "tx_sob", pmt.PMT_T),
        tag(SPLIT, "tx_time", tx_time(second)),
        tag(N - 1, "tx_eob", pmt.PMT_T),
    ]
    tb = gr.top_block()
    src = blocks.vector_source_c(data.tolist(), False, 1, tags)
    sink = grzmq.push_sink(gr.sizeof_gr_complex, 1, endpoint, 100, True, -1, bind=False)
    tb.connect(src, sink)
    tb.run()

    want = f"{first}:{SPLIT};{second}:{N - SPLIT}"
    deadline = time.monotonic() + 30
    while setting(server, "tx_bursts") != want and time.monotonic() < deadline:
        time.sleep(0.1)
    assert setting(server, "tx_bursts") == want
    sent = np.fromfile(capture, dtype=np.complex64)
    np.testing.assert_array_equal(sent, data)
