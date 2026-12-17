#!/usr/bin/env python3
"""Generate golden PMT and zeromq message bytes using GNU Radio itself.

Writes one ``name hex`` line per case. Run inside an image with GNU Radio,
e.g. the ``grcompat`` Docker stage:

    python3 tools/gen_pmt_fixtures.py tests/wire/fixtures/gr_golden.txt
"""

import argparse
import os
import sys
import tempfile

import numpy as np
import pmt
import zmq
from gnuradio import blocks, gr
from gnuradio import zeromq as grzmq


def make_dict(items):
    """A PMT dict whose serialized order is sorted by key."""
    d = pmt.make_dict()
    for key in sorted(items, reverse=True):
        d = pmt.dict_add(d, pmt.intern(key), items[key])
    return d


def pmt_cases():
    """Named PMTs; names are matched by the C++ tests."""
    rx_time = pmt.make_tuple(pmt.from_uint64(1700000000), pmt.from_double(0.25))
    return {
        "true": pmt.PMT_T,
        "false": pmt.PMT_F,
        "null": pmt.PMT_NIL,
        "long_zero": pmt.from_long(0),
        "long_neg": pmt.from_long(-5),
        "long_i32max": pmt.from_long(2**31 - 1),
        "long_i32min": pmt.from_long(-(2**31)),
        "long_big": pmt.from_long(2**40),
        "long_bigneg": pmt.from_long(-(2**40) - 3),
        "uint64_zero": pmt.from_uint64(0),
        "uint64_max": pmt.from_uint64(2**64 - 1),
        "double": pmt.from_double(1.5),
        "double_neg": pmt.from_double(-2.0e9),
        "symbol": pmt.intern("rx_freq"),
        "symbol_empty": pmt.intern(""),
        "u8vector": pmt.init_u8vector(4, [0, 1, 127, 255]),
        "complex": pmt.from_complex(1.25 - 0.5j),
        "rx_time": rx_time,
        "tuple_empty": pmt.make_tuple(),
        "tuple_nested": pmt.make_tuple(
            pmt.from_long(1), pmt.make_tuple(pmt.intern("a"), pmt.PMT_T)
        ),
        "dict": make_dict(
            {
                "kind": pmt.intern("overflow"),
                "time": rx_time,
            }
        ),
        "dict_one": make_dict({"a": pmt.from_double(3.0)}),
        "tuple_nil": pmt.make_tuple(pmt.PMT_NIL, pmt.from_long(1)),
        "list": pmt.list3(pmt.from_long(1), pmt.intern("b"), pmt.PMT_F),
        "pair": pmt.cons(pmt.intern("a"), pmt.from_long(2)),
        "pmt_vector": pmt.make_vector(2, pmt.from_long(7)),
        "s8vector": pmt.init_s8vector(2, [-1, 1]),
        "u16vector": pmt.init_u16vector(2, [1, 65535]),
        "s16vector": pmt.init_s16vector(2, [-2, 3]),
        "u32vector": pmt.init_u32vector(1, [4000000000]),
        "s32vector": pmt.init_s32vector(1, [-4]),
        "u64vector": pmt.init_u64vector(1, [2**63]),
        "s64vector": pmt.init_s64vector(1, [-(2**40)]),
        "f32vector": pmt.init_f32vector(2, [0.5, -1.0]),
        "f64vector": pmt.init_f64vector(1, [0.125]),
        "c32vector": pmt.init_c32vector(1, [1 + 2j]),
        "c64vector": pmt.init_c64vector(1, [-1 - 0.5j]),
    }


def capture_messages(data, tags, with_tags):
    """Run vector_source -> push_sink and return the raw messages."""
    with tempfile.TemporaryDirectory() as tmp:
        addr = "ipc://" + os.path.join(tmp, "golden")
        ctx = zmq.Context()
        pull = ctx.socket(zmq.PULL)
        pull.bind(addr)
        tb = gr.top_block()
        src = blocks.vector_source_c(data, False, 1, tags)
        sink = grzmq.push_sink(gr.sizeof_gr_complex, 1, addr, 100, with_tags, -1, False)
        tb.connect(src, sink)
        tb.run()
        messages = []
        while pull.poll(1000):
            messages.append(pull.recv())
        pull.close(0)
        ctx.term()
    return messages


def message_cases():
    """Whole messages as GNU Radio's zeromq sink writes them."""
    data = (np.arange(4) + 1j * np.arange(4, 8)).astype(np.complex64)
    tags = [
        gr.python_to_tag(
            (
                0,
                pmt.intern("rx_time"),
                pmt.make_tuple(pmt.from_uint64(5), pmt.from_double(0.5)),
                pmt.PMT_F,
            )
        ),
        gr.python_to_tag((2, pmt.intern("rx_freq"), pmt.from_double(1.0e9), pmt.PMT_F)),
    ]
    squelch = [
        gr.python_to_tag((1, pmt.intern("squelch_sob"), pmt.PMT_NIL, pmt.PMT_F)),
        gr.python_to_tag((3, pmt.intern("squelch_eob"), pmt.PMT_NIL, pmt.PMT_F)),
    ]
    return {
        "msg_tags": capture_messages(data, tags, True),
        "msg_squelch": capture_messages(data, squelch, True),
        "msg_notags": capture_messages(data, [], True),
        "msg_raw": capture_messages(data, [], False),
    }


def main():
    """Write the fixture file."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output")
    args = parser.parse_args()
    lines = [f"{name} {pmt.serialize_str(p).hex()}" for name, p in pmt_cases().items()]
    for name, messages in message_cases().items():
        if len(messages) != 1:
            sys.exit(f"{name}: expected one message, got {len(messages)}")
        lines.append(f"{name} {messages[0].hex()}")
    with open(args.output, "w", encoding="ascii") as out:
        out.write("\n".join(lines) + "\n")
    print(f"wrote {len(lines)} cases to {args.output}", file=sys.stderr)


if __name__ == "__main__":
    main()
