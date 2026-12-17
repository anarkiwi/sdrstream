"""sdrstreamd's squelched receive streams against GNU Radio's stock
analog.pwr_squelch_cc, run on a plain stream of the same radio."""

import time

import numpy as np
import pmt
import pytest
from gnuradio import analog, blocks, gr
from gnuradio import zeromq as grzmq

from grcompat import ctl_call, run_until, sdrstreamd

N = 40000
THRESHOLD_DB = -20.0
ALPHA = 0.2
SQUELCH_KEYS = ("squelch_sob", "squelch_eob")

# (stream id, socket, ramp); None: no squelch.
STREAMS = [
    ("plain", "PUSH", None),
    ("sq", "PUSH", 0),
    ("ramped", "PUSH", 4),
    ("pub", "PUB", 0),
]


@pytest.fixture(name="server")
def fixture_server(tmp_path):
    """An sdrstreamd on a Unix socket; its address for sdrstreamctl."""
    yield from sdrstreamd(tmp_path)


def stream_yaml(stream_id, socket, ramp):
    """A stream_create request for a CF32 tagged stream of radio r."""
    squelch = ""
    if ramp is not None:
        squelch = (
            f", squelch: {{threshold_db: {THRESHOLD_DB}, alpha: {ALPHA}, "
            f"ramp: {ramp}, tags: true}}"
        )
    return f"""
- stream_create:
    stream_id: {stream_id}
    radio_id: r
    wire_format: CF32
    lifetime: PERSISTENT
    zmq: {{socket: {socket}, endpoints: ['tcp://127.0.0.1:0'], tags: true{squelch}}}
- stream_start: {{stream_id: {stream_id}}}
"""


def setup(server):
    """Open the sim radio sending ADS-B frames, in MANUAL mode so every
    stream starts at the same item; each stream's endpoint."""
    requests = """
- radio_open:
    radio_id: r
    driver_args: driver=sdrstream_sim,serial=gr-squelch
    lifetime: PERSISTENT
    rx_mode: MANUAL
    settings: {signal: adsb, adsb_interval_us: '2000'}
    channels: [{channel: 0, freq: 1090e6, rate: 1e6}]
"""
    requests += "".join(stream_yaml(*s) for s in STREAMS)
    replies = ctl_call(server, requests)
    endpoints = {}
    for (stream_id, _, ramp), reply in zip(STREAMS, replies[1::2]):
        created = reply["stream_create"]
        endpoints[stream_id] = created["endpoints"][0]
        if ramp is not None:
            assert float(created["squelch"]["alpha"]) == ALPHA
    return endpoints


def receive(server, endpoints):
    """Receive N samples of every stream in one flowgraph; its sinks."""
    tb = gr.top_block()
    sinks = {}
    for stream_id, socket, _ in STREAMS:
        make = grzmq.sub_source if socket == "PUB" else grzmq.pull_source
        src = make(
            gr.sizeof_gr_complex, 1, endpoints[stream_id], pass_tags=True, bind=False
        )
        sinks[stream_id] = blocks.vector_sink_c()
        tb.connect(src, sinks[stream_id])

    def done():
        return all(len(s.data()) >= N for s in sinks.values())

    def command():
        # Let the subscription reach the server before any sample is sent.
        time.sleep(1.0)
        ctl_call(
            server,
            "stream_command: {radio_id: r, mode: NUM_SAMPS_AND_DONE, "
            f"num_samples: {N}}}",
        )

    run_until(tb, done, timeout=30, started=command)
    assert done()
    return sinks


def squelch_tags(sink):
    """The (offset, key) of a sink's squelch tags; every value is PMT_NIL."""
    out = []
    for t in sink.tags():
        key = pmt.symbol_to_string(t.key)
        if key in SQUELCH_KEYS:
            assert pmt.is_null(t.value), key
            out.append((t.offset, key))
    return out


def gnuradio_squelch(samples, ramp):
    """Samples through stock pwr_squelch_cc, not gating; its output and
    squelch tags."""
    tb = gr.top_block()
    src = blocks.vector_source_c(samples.tolist(), False)
    squelch = analog.pwr_squelch_cc(THRESHOLD_DB, ALPHA, ramp, False)
    sink = blocks.vector_sink_c()
    tb.connect(src, squelch, sink)
    tb.run()
    return np.asarray(sink.data(), dtype=np.complex64), squelch_tags(sink)


def test_squelched_streams_match_gnuradio(server):
    """Each squelched stream is GNU Radio's pwr_squelch_cc of the plain
    stream, sample for sample, with its squelch_sob / squelch_eob tags on
    the same items; a stock sub_source sees the same tags."""
    endpoints = setup(server)
    sinks = receive(server, endpoints)
    data = {k: np.asarray(s.data(), dtype=np.complex64)[:N] for k, s in sinks.items()}
    plain = data["plain"]
    assert np.count_nonzero(plain) == N
    for stream_id, ramp in (("sq", 0), ("ramped", 4)):
        want, want_tags = gnuradio_squelch(plain, ramp)
        np.testing.assert_allclose(data[stream_id], want, rtol=0, atol=1e-6)
        got_tags = [t for t in squelch_tags(sinks[stream_id]) if t[0] < N]
        assert got_tags == [t for t in want_tags if t[0] < N]
        # ADS-B frames are a small part of the stream.
        assert len(got_tags) >= 2 * 18
        assert np.count_nonzero(data[stream_id]) < N // 5
    np.testing.assert_array_equal(data["pub"], data["sq"])
    assert squelch_tags(sinks["pub"]) == squelch_tags(sinks["sq"])
