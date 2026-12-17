#!/usr/bin/env python3
"""Generate golden power squelch output using GNU Radio's pwr_squelch_cc.

Writes input.cf32 (on the CS8 grid), <case>.cf32 outputs and cases.txt
(name threshold_db alpha ramp offset:sob|eob...). Run with GNU Radio, e.g.
in the grcompat-deps stage: tools/gen_squelch_fixtures.py tests/dsp/fixtures
"""

import argparse
import os
import sys
import time

import numpy as np
import pmt
from gnuradio import analog, blocks, gr

SAMPLES = 8192
SEED = 1090
NOISE_DB = -30.0

# (start, length, level dB, kind: tone, pulses (PPM-like on/off chips) or noise)
BURSTS = (
    (0, 300, -6.0, "tone"),
    (1000, 2000, -3.0, "tone"),
    (3500, 6, 0.0, "tone"),
    (4200, 300, -10.0, "pulses"),
    (5000, 800, -20.0, "noise"),
    (6200, 40, -12.0, "tone"),
    (6260, 40, -12.0, "tone"),
    (7900, 292, -6.0, "noise"),
)

# name: (threshold dB, alpha, ramp)
CASES = {
    "slow": (-20.0, 0.01, 0),
    "slow_ramp": (-20.0, 0.01, 16),
    "fast": (-10.0, 0.1, 0),
    "fast_ramp": (-10.0, 0.1, 5),
    "sensitive_ramp": (-25.0, 0.001, 32),
    "instant": (-15.0, 1.0, 0),
    "instant_ramp": (-15.0, 1.0, 3),
    "adsb": (-15.0, 0.3, 2),
}


def make_input(rng):
    """Noise with bursts, quantized to the CS8 grid."""
    n = np.arange(SAMPLES)
    sigma = np.sqrt(10 ** (NOISE_DB / 10) / 2)
    x = sigma * (rng.standard_normal(SAMPLES) + 1j * rng.standard_normal(SAMPLES))
    for start, length, level_db, kind in BURSTS:
        amp = 10 ** (level_db / 20)
        idx = n[start : start + length]
        if kind == "tone":
            burst = amp * np.exp(2j * np.pi * 0.05 * idx)
        elif kind == "pulses":
            burst = amp * ((idx // 2) % 3 != 1) * np.exp(2j * np.pi * 0.11 * idx)
        else:
            noise = rng.standard_normal((2, len(idx)))
            burst = amp / np.sqrt(2) * (noise[0] + 1j * noise[1])
        x[idx] += burst
    re = np.clip(np.round(x.real * 127), -128, 127) / 127
    im = np.clip(np.round(x.imag * 127), -128, 127) / 127
    return (re + 1j * im).astype(np.complex64)


def run_squelch(data, threshold, alpha, ramp):
    """Output samples and sorted (offset, key) tags of a stock pwr_squelch_cc."""
    tb = gr.top_block()
    src = blocks.vector_source_c(data.tolist(), False)
    squelch = analog.pwr_squelch_cc(threshold, alpha, ramp, False)
    sink = blocks.vector_sink_c()
    tb.connect(src, squelch, sink)
    tb.run()
    out = np.asarray(sink.data(), dtype=np.complex64)
    tags = [(t.offset, pmt.symbol_to_string(t.key)) for t in sink.tags()]
    return out, sorted(tags)


def main():
    """Write the fixtures."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", help="fixture directory")
    args = parser.parse_args()
    os.makedirs(args.output, exist_ok=True)
    data = make_input(np.random.default_rng(SEED))
    data.tofile(os.path.join(args.output, "input.cf32"))
    lines = []
    started = time.monotonic()
    for i, (name, (threshold, alpha, ramp)) in enumerate(CASES.items(), 1):
        out, tags = run_squelch(data, threshold, alpha, ramp)
        if len(out) != len(data):
            sys.exit(f"{name}: {len(out)} output samples for {len(data)} input")
        out.tofile(os.path.join(args.output, f"{name}.cf32"))
        edges = " ".join(f"{off}:{key.removeprefix('squelch_')}" for off, key in tags)
        lines.append(f"{name} {threshold!r} {alpha!r} {ramp} {edges}".rstrip())
        elapsed = time.monotonic() - started
        print(
            f"[{i}/{len(CASES)}] {name}: {len(tags)} tags "
            f"({elapsed:.1f}s, {i / elapsed:.1f} cases/s)",
            file=sys.stderr,
        )
    with open(os.path.join(args.output, "cases.txt"), "w", encoding="ascii") as f:
        f.write("\n".join(lines) + "\n")


if __name__ == "__main__":
    main()
