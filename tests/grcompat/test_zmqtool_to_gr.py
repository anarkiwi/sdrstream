"""sdrstream-zmqtool messages (the wire encoder) read by GNU Radio sources."""

import json

import numpy as np
import pmt
import pytest
from gnuradio import gr
from gnuradio import zeromq as grzmq

from grcompat import (
    finish_tool,
    item_size,
    pattern,
    run_until,
    sink_for,
    sink_scalars,
    start_tool,
    time_typed,
    typed,
)

START = 1000
ITEMS = 5000
PER_MESSAGE = 333

RX_ERROR = typed(
    "dict",
    {"kind": typed("symbol", "overflow"), "time": time_typed(7, 0.5)},
)
NESTED = typed("tuple", [typed("long", 1), typed("tuple", [typed("symbol", "a")])])

# (offset, key, tag spec type and value, value as typed JSON)
TAGS = [
    (1000, "rx_time", "time:1700000000250000000", time_typed(1700000000, 0.25)),
    (1010, "rx_freq", "double:1090000000", typed("double", 1.09e9)),
    (1020, "count", f"uint64:{2**64 - 1}", typed("uint64", 2**64 - 1)),
    (1030, "small", "long:-5", typed("long", -5)),
    (1040, "big", f"long:{-(2**40)}", typed("long", -(2**40))),
    (1050, "rx_eob", "bool:true", typed("bool", True)),
    (1060, "name", "symbol:overflow", typed("symbol", "overflow")),
    (1070, "iq", "complex:1.5,-2", typed("complex", [1.5, -2.0])),
    (1080, "rx_error", "json:" + json.dumps(RX_ERROR), RX_ERROR),
    (1090, "nested", "json:" + json.dumps(NESTED), NESTED),
    (1100, "raw", "json:" + json.dumps(typed("raw", "00ff")), typed("raw", "00ff")),
    (1332, "edge", "long:1", typed("long", 1)),
    (5999, "last", "uint64:3", typed("uint64", 3)),
]


def to_typed(p):
    """A PMT as typed JSON, as sdrstream-zmqtool prints values."""
    checks = [
        (pmt.is_bool, lambda: typed("bool", pmt.to_bool(p))),
        (pmt.is_symbol, lambda: typed("symbol", pmt.symbol_to_string(p))),
        (pmt.is_uint64, lambda: typed("uint64", pmt.to_uint64(p))),
        (pmt.is_integer, lambda: typed("long", pmt.to_long(p))),
        (pmt.is_real, lambda: typed("double", pmt.to_double(p))),
        (
            pmt.is_complex,
            lambda: typed("complex", [pmt.to_complex(p).real, pmt.to_complex(p).imag]),
        ),
        (pmt.is_u8vector, lambda: typed("raw", bytes(pmt.u8vector_elements(p)).hex())),
        (
            pmt.is_tuple,
            lambda: typed(
                "tuple", [to_typed(pmt.tuple_ref(p, i)) for i in range(pmt.length(p))]
            ),
        ),
        (
            pmt.is_dict,
            lambda: typed(
                "dict",
                {
                    pmt.symbol_to_string(k): to_typed(pmt.dict_ref(p, k, pmt.PMT_NIL))
                    for k in (
                        pmt.nth(i, pmt.dict_keys(p))
                        for i in range(pmt.length(pmt.dict_keys(p)))
                    )
                },
            ),
        ),
    ]
    for check, convert in checks:
        if check(p):
            return convert()
    raise AssertionError(f"unexpected PMT {p}")


def source(socket, fmt, addr, tags):
    """A GNU Radio zeromq source connecting to addr."""
    make = grzmq.pull_source if socket == "push" else grzmq.sub_source
    return make(item_size(fmt), 1, addr, pass_tags=tags, bind=False)


def publish(socket, fmt, addr, tags, extra=()):
    """Start sdrstream-zmqtool sending the test pattern."""
    args = [
        "pub",
        addr,
        "--socket",
        socket,
        "--format",
        fmt,
        "--items",
        str(ITEMS),
        "--per-message",
        str(PER_MESSAGE),
        "--start",
        str(START),
        "--wait-subscriber-ms",
        "20000",
    ]
    if tags:
        args.append("--tags")
        for offset, key, spec, _ in TAGS:
            args += ["--tag", f"{offset}:{key}:{spec}"]
    return start_tool(*args, *extra)


def receive(socket, fmt, addr, tags):
    """Run a flowgraph from a zeromq source until every sample arrived."""
    tb = gr.top_block()
    sink = sink_for(fmt)
    want = 2 * ITEMS if fmt != "cf32" else ITEMS
    tb.connect(source(socket, fmt, addr, tags), sink)
    assert run_until(tb, lambda: len(sink.data()) >= want)
    return sink


@pytest.mark.parametrize("tags", [True, False], ids=["tags", "raw"])
@pytest.mark.parametrize("socket", ["push", "pub"])
@pytest.mark.parametrize("fmt", ["cf32", "cs16", "cs8", "cu8"])
def test_source(fmt, socket, tags, tmp_path):
    """GNU Radio receives every sample and every tag."""
    addr = f"ipc://{tmp_path}/s"
    tool = publish(socket, fmt, addr, tags)
    sink = receive(socket, fmt, addr, tags)
    finish_tool(tool)
    np.testing.assert_array_equal(sink_scalars(fmt, sink), pattern(fmt, START, ITEMS))
    got = [
        (t.offset, pmt.symbol_to_string(t.key), to_typed(t.value)) for t in sink.tags()
    ]
    # GNU Radio's sources number items from their own start.
    want = [(o - START, k, v) for o, k, _, v in TAGS] if tags else []
    assert got == want


def test_tags_without_samples(tmp_path):
    """Messages of tags alone are accepted; GNU Radio only keeps tags that
    fall on samples it outputs, so their tags are not seen."""
    addr = f"ipc://{tmp_path}/s"
    tool = publish(
        "push",
        "cf32",
        addr,
        True,
        [
            "--tag-only",
            "1500:rx_error:json:" + json.dumps(RX_ERROR),
            "--tag-only",
            f"{START + ITEMS}:end:bool:true",
        ],
    )
    sink = receive("push", "cf32", addr, True)
    _, err = finish_tool(tool)
    assert f"{ITEMS // PER_MESSAGE + 1 + 2} messages" in err
    np.testing.assert_array_equal(
        sink_scalars("cf32", sink), pattern("cf32", START, ITEMS)
    )
    keys = [pmt.symbol_to_string(t.key) for t in sink.tags()]
    assert keys == [k for _, k, _, _ in TAGS]
