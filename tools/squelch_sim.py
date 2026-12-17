#!/usr/bin/env python3
"""Simulate the noise floor referenced power squelch on noise alone.

Prints, per threshold (dB above the floor), the fraction of noise items
opened after the warm-up and the opens per second, e.g.
tools/squelch_sim.py --thresholds 4:14:0.5 --seconds 20 (needs numba, tqdm).
"""

import argparse
import math
import sys

import numba
import numpy as np
from tqdm import tqdm

NOISE_QUANTILE = 0.25
QUANTILE_Z = -0.6744897501960817
MIN_FLOOR = 1e-20
MIN_BLOCK = 16


def quantile_ratio(n):
    """The NOISE_QUANTILE quantile of the mean of n unit-mean exponential
    variates relative to the mean (Wilson-Hilferty), as squelch.cpp."""
    v = 1.0 / (9.0 * max(n, 1))
    c = 1.0 - v + QUANTILE_Z * math.sqrt(v)
    return max(c**3, 1e-6)


def block_thresholds(power, block, blocks, ratio):
    """The squelch threshold for each block of power (NaN while warming
    up): the floor estimated at the end of each update block, times ratio."""
    count = len(power) // block
    means = power[: count * block].reshape(count, block).mean(axis=1)
    thresholds = np.full(count + 1, np.nan)
    every = max(1, blocks // 64)
    qratio = quantile_ratio(block)
    k = int(NOISE_QUANTILE * (blocks - 1))
    for end in range(blocks - 1, count, every):
        window = means[end - blocks + 1 : end + 1]
        floor = max(np.partition(window, k)[k] / qratio, MIN_FLOOR)
        thresholds[end + 1 : end + 1 + every] = floor * ratio
    return thresholds


@numba.njit(cache=True)
def gate(power, alpha, thresholds, block, timing):
    """Per-item open (1) or closed (0) output of an extended squelch without
    a ramp; timing is (pre, hold, min_open) in items."""
    gains = np.ones(power.shape[0], dtype=np.uint8)
    pwr = 0.0
    is_open = False
    held = 0
    opened = 0
    for i in range(power.shape[0]):
        pwr = alpha * power[i] + (1.0 - alpha) * pwr
        threshold = thresholds[i // block]
        if np.isnan(threshold):
            continue
        mute = pwr < threshold
        if not is_open:
            if mute:
                gains[i] = 0
            else:
                is_open = True
                held = 0
                opened = 1
                gains[max(0, i - timing[0]) : i] = 1
            continue
        if not mute:
            held = 0
        elif held < timing[1]:
            held += 1
        elif opened >= timing[2]:
            held = 0
            is_open = False
            gains[i] = 0
            continue
        if opened < timing[2]:
            opened += 1
    return gains


def noise_power(rng, n, cu8_lsb):
    """|x|^2 of n items of complex Gaussian noise: unit power, or quantized
    to CU8 with cu8_lsb LSB standard deviation per component."""
    if cu8_lsb <= 0:
        x = rng.standard_normal((n, 2)) * np.sqrt(0.5)
    else:
        q = np.rint(127.5 + cu8_lsb * rng.standard_normal((n, 2)))
        x = (np.clip(q, 0, 255) - 127.5) / 127.5
    return np.einsum("ij,ij->i", x, x)


def parse_range(text):
    """START:STOP:STEP (inclusive) or comma separated values."""
    if ":" in text:
        start, stop, step = (float(v) for v in text.split(":"))
        return np.round(np.arange(start, stop + step / 2, step), 6)
    return np.array([float(v) for v in text.split(",")])


def items(seconds, rate):
    """Seconds as items at rate, a positive duration at least one."""
    return max(1, round(seconds * rate)) if seconds > 0 else 0


def squelch_items(a):
    """The squelch's filter gain and item counts at a.rate."""
    block = max(MIN_BLOCK, round(a.block * a.rate))
    return {
        "alpha": 1.0 - math.exp(-1.0 / (a.tau * a.rate)),
        "block": block,
        "blocks": max(1, math.ceil(a.noise_window * a.rate / block)),
        "timing": (
            items(a.pre, a.rate),
            round(a.hold * a.rate),
            items(a.min_open, a.rate),
        ),
    }


def trial(power, cfg, thresholds, done):
    """Items opened and opens after warm-up, per threshold, over power."""
    warm = cfg["block"] * cfg["blocks"]
    counts = np.zeros((2, len(thresholds)))
    for t, db in enumerate(thresholds):
        per_block = block_thresholds(
            power, cfg["block"], cfg["blocks"], 10 ** (db / 10)
        )
        after = gate(power, cfg["alpha"], per_block, cfg["block"], cfg["timing"])
        after = after[warm:].astype(np.int8)
        counts[:, t] = np.count_nonzero(after), np.count_nonzero(np.diff(after) == 1)
        done.update()
    return counts


def simulate(a, rng, thresholds):
    """Items opened and opens per threshold over a.trials runs of noise,
    the items counted after warm-up, and the squelch's settings."""
    cfg = squelch_items(a)
    warm = cfg["block"] * cfg["blocks"]
    n = int(a.seconds * a.rate) + warm
    counts = np.zeros((2, len(thresholds)))
    with tqdm(total=a.trials * len(thresholds), unit="run", file=sys.stderr) as done:
        for _ in range(a.trials):
            counts += trial(noise_power(rng, n, a.cu8_lsb), cfg, thresholds, done)
    pre, hold, min_open = cfg["timing"]
    setup = f"alpha {cfg['alpha']:.4f}, block {cfg['block']}, blocks "
    setup += f"{cfg['blocks']}, pre {pre}, hold {hold}, min_open {min_open}"
    return counts, a.trials * (n - warm), setup


def main(argv=None):
    """Print the noise-only open fraction for each threshold."""
    p = argparse.ArgumentParser(description=__doc__.split("\n", maxsplit=1)[0])
    p.add_argument("--rate", type=float, default=2.4e6)
    p.add_argument("--tau", type=float, default=1e-6)
    p.add_argument("--pre", type=float, default=10e-6)
    p.add_argument("--hold", type=float, default=8e-6)
    p.add_argument("--min-open", type=float, default=125e-6)
    p.add_argument("--noise-window", type=float, default=0.5)
    p.add_argument("--block", type=float, default=50e-6, help="noise block, s")
    p.add_argument("--thresholds", default="4:14:1", help="dB above the floor")
    p.add_argument("--seconds", type=float, default=5.0, help="noise per trial")
    p.add_argument("--trials", type=int, default=2)
    p.add_argument("--cu8-lsb", type=float, default=0.0, help="0: unquantized")
    p.add_argument("--seed", type=int, default=1090)
    a = p.parse_args(argv)
    thresholds = parse_range(a.thresholds)
    (opened, opens), counted, setup = simulate(
        a, np.random.default_rng(a.seed), thresholds
    )
    seconds = counted / a.rate
    print(f"rate {a.rate:g}, {setup}, {seconds:g} s of noise after warm-up")
    print("threshold_db  open_%      opens_per_s")
    for db, o, k in zip(thresholds, opened, opens):
        print(f"{db:11.2f}  {100 * o / counted:10.5f}  {k / seconds:11.3f}")


if __name__ == "__main__":
    main()
