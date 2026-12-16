"""GNU Radio zeromq sinks read by sdrstream-zmqtool (the wire decoder)."""

import json
import numpy as np
import pmt
import pytest
from gnuradio import blocks, gr
from gnuradio import zeromq as grzmq

from grcompat import (
    finish_tool,
    item_size,
    run_until,
    start_tool,
    tag,
    time_typed,
    typed,
)

N = 4096

RX_ERROR = pmt.dict_add(
    pmt.dict_add(
        pmt.make_dict(),
        pmt.intern("time"),
        pmt.make_tuple(pmt.from_uint64(7), pmt.from_double(0.5)),
    ),
    pmt.intern("kind"),
    pmt.intern("overflow"),
)

# (offset, key, PMT value, value as sdrstream-zmqtool prints it)
TAGS = [
    (
        0,
        "rx_time",
        pmt.make_tuple(pmt.from_uint64(1700000000), pmt.from_double(0.25)),
        time_typed(1700000000, 0.25),
    ),
    (1, "rx_freq", pmt.from_double(1.09e9), typed("double", 1.09e9)),
    (2, "count", pmt.from_uint64(2**63 + 1), typed("uint64", 2**63 + 1)),
    (3, "small", pmt.from_long(-7), typed("long", -7)),
    (4, "big", pmt.from_long(-(2**40)), typed("long", -(2**40))),
    (5, "rx_eob", pmt.PMT_T, typed("bool", True)),
    (6, "flag", pmt.PMT_F, typed("bool", False)),
    (7, "name", pmt.intern("overflow"), typed("symbol", "overflow")),
    (8, "iq", pmt.from_complex(1.5 - 2j), typed("complex", [1.5, -2.0])),
    (
        9,
        "rx_error",
        RX_ERROR,
        typed(
            "dict",
            {"kind": typed("symbol", "overflow"), "time": time_typed(7, 0.5)},
        ),
    ),
    (
        10,
        "tuple",
        pmt.make_tuple(pmt.from_long(1), pmt.make_tuple(pmt.intern("a"))),
        typed("tuple", [typed("long", 1), typed("tuple", [typed("symbol", "a")])]),
    ),
    (11, "raw", pmt.init_u8vector(3, [0, 1, 255]), typed("raw", "0001ff")),
    (
        12,
        "floats",
        pmt.init_f32vector(2, [0.5, -1.0]),
        typed("tuple", [typed("double", 0.5), typed("double", -1.0)]),
    ),
    (13, "null", pmt.PMT_NIL, typed("null")),
    (N - 1, "rx_eob", pmt.PMT_T, typed("bool", True)),
]

SOURCES = {
    "cf32": lambda data, tags: blocks.vector_source_c(
        data.view(np.complex64), False, 1, tags
    ),
    "cs16": lambda data, tags: blocks.vector_source_s(data, False, 2, tags),
    "cs8": lambda data, tags: blocks.vector_source_b(
        data.view(np.uint8), False, 2, tags
    ),
}

DTYPES = {"cf32": np.float32, "cs16": np.int16, "cs8": np.int8}


def random_scalars(fmt, n):
    """Random interleaved scalars of a format."""
    rng = np.random.default_rng(1)
    if fmt == "cf32":
        return rng.standard_normal(2 * n).astype(np.float32)
    info = np.iinfo(DTYPES[fmt])
    return rng.integers(info.min, info.max, 2 * n, endpoint=True).astype(DTYPES[fmt])


def subscribe(addr, out, *args):
    """Start sdrstream-zmqtool reading tagged messages into a file."""
    return start_tool(
        "sub", addr, "--tags", "--timeout-ms", "20000", "--output", str(out), *args
    )


@pytest.mark.parametrize("fmt", sorted(SOURCES))
def test_push_sink(fmt, tmp_path):
    """Every item and tag of a finite stream arrives intact."""
    addr = f"ipc://{tmp_path}/s"
    data = random_scalars(fmt, N)
    tb = gr.top_block()
    tb.connect(
        SOURCES[fmt](data, [tag(o, k, v) for o, k, v, _ in TAGS]),
        grzmq.push_sink(item_size(fmt), 1, addr, pass_tags=True, bind=True),
    )
    tool = subscribe(
        addr,
        tmp_path / "payload",
        "--socket",
        "pull",
        "--format",
        fmt,
        "--items",
        str(N),
    )
    run_until(tb, lambda: tool.poll() is not None)
    messages, _ = finish_tool(tool)
    np.testing.assert_array_equal(
        np.fromfile(tmp_path / "payload", dtype=DTYPES[fmt]), data
    )
    counts = [m["n"] for m in messages]
    assert [m["offset"] for m in messages] == list(np.cumsum([0] + counts[:-1]))
    got = [(t["offset"], t["key"], t["value"]) for m in messages for t in m["tags"]]
    assert got == [(o, k, j) for o, k, _, j in TAGS]
    for m in messages:
        for t in m["tags"]:
            assert m["offset"] <= t["offset"] < m["offset"] + m["n"]


def repeating_pub(addr, data):
    """A flowgraph publishing data over and over, tagged each time."""
    tags = [
        tag(0, "rx_time", pmt.make_tuple(pmt.from_uint64(1), pmt.from_double(0.0))),
        tag(500, "rx_freq", pmt.from_double(2.4e9)),
    ]
    tb = gr.top_block()
    tb.connect(
        blocks.vector_source_c(data, True, 1, tags),
        blocks.throttle(gr.sizeof_gr_complex, 200000),
        grzmq.pub_sink(gr.sizeof_gr_complex, 1, addr, pass_tags=True, bind=True),
    )
    return tb


def test_pub_sink(tmp_path):
    """A subscriber joining a running stream sees consistent items and tags."""
    addr = f"ipc://{tmp_path}/s"
    period = 1000
    want = random_scalars("cf32", period).view(np.complex64)
    tb = repeating_pub(addr, want)
    tool = subscribe(addr, tmp_path / "payload", "--items", str(10 * period))
    assert run_until(tb, lambda: tool.poll() is not None)
    messages, _ = finish_tool(tool)
    payload = np.fromfile(tmp_path / "payload", dtype=np.complex64)
    assert len(payload) == sum(m["n"] for m in messages) >= 10 * period
    starts = np.cumsum([0] + [m["n"] for m in messages])
    for m, at in zip(messages, starts):
        idx = (m["offset"] + np.arange(m["n"])) % period
        np.testing.assert_array_equal(payload[at : at + m["n"]], want[idx])
    seen = {
        (t["offset"] % period, t["key"], json.dumps(t["value"]))
        for m in messages
        for t in m["tags"]
    }
    assert seen and seen <= {
        (0, "rx_time", json.dumps(time_typed(1, 0.0))),
        (500, "rx_freq", json.dumps(typed("double", 2.4e9))),
    }
