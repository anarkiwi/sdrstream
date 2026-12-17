"""dump1090 decoding the sdrstream_sim radio's ADS-B signal, piped from
sdrstreamctl rx over the Unix socket and ipc://, and over TCP, plain or
squelched and compressed, and from recordings with and without the
automatic squelch."""

import json
import os
import shutil
import socket
import subprocess
import time
from pathlib import Path

import numpy as np
import pytest

SDRSTREAMD = os.environ.get("SDRSTREAMD") or shutil.which("sdrstreamd")
SDRSTREAMCTL = os.environ.get("SDRSTREAMCTL") or shutil.which("sdrstreamctl")
DUMP1090 = os.environ.get("DUMP1090") or shutil.which("dump1090")
CONFIG = Path(__file__).with_name("adsb_sim.yaml")

# The simulated aircraft (soapy_sim/sim_adsb.hpp).
ICAO = "c0ffee"
CALLSIGN = "SDRSTRM1"
LAT = 37.6188
LON = -122.375
ALTITUDE = 10000
DECODE_SECONDS = 30


def free_port():
    """A TCP port nothing is listening on."""
    with socket.socket() as sock:
        sock.bind(("127.0.0.1", 0))
        return sock.getsockname()[1]


def start_server(sock, tcp):
    """sdrstreamd on a Unix socket and TCP, once it is listening."""
    assert SDRSTREAMD, "sdrstreamd not found"
    # pylint: disable-next=consider-using-with
    proc = subprocess.Popen(
        [SDRSTREAMD, "--unix", str(sock), "--listen", tcp, "--status-interval", "0"],
        stdout=subprocess.DEVNULL,
        stderr=subprocess.DEVNULL,
    )
    deadline = time.monotonic() + 20
    while not sock.exists() and time.monotonic() < deadline:
        assert proc.poll() is None, "sdrstreamd exited"
        time.sleep(0.05)
    assert sock.exists(), "sdrstreamd did not start"
    return proc


def stop_server(proc):
    """Stop sdrstreamd."""
    proc.terminate()
    proc.wait(timeout=30)


@pytest.fixture(name="server")
def fixture_server(tmp_path):
    """sdrstreamd on a Unix socket and TCP: (unix target, tcp target)."""
    sock = tmp_path / "sdrstream.sock"
    tcp = f"127.0.0.1:{free_port()}"
    proc = start_server(sock, tcp)
    yield f"unix:{sock}", tcp
    stop_server(proc)


def aircraft(json_dir):
    """The aircraft dump1090 has written, by ICAO address."""
    try:
        data = json.loads((json_dir / "aircraft.json").read_text())
    except (FileNotFoundError, json.JSONDecodeError):
        return {}
    return {a["hex"]: a for a in data.get("aircraft", [])}


def decoded(json_dir, deadline):
    """Wait for the simulated aircraft with identification and position."""
    seen = {}
    while time.monotonic() < deadline:
        seen = aircraft(json_dir).get(ICAO, {})
        if "lat" in seen and "flight" in seen:
            return seen
        time.sleep(0.25)
    return seen


def run_pipeline(server, extra, tmp_path):
    """sdrstreamctl rx piped into dump1090 until the aircraft is decoded;
    the aircraft and sdrstreamctl's exit status once dump1090 has exited."""
    assert SDRSTREAMCTL, "sdrstreamctl not found"
    assert DUMP1090, "dump1090 not found"
    json_dir = tmp_path / "json"
    json_dir.mkdir()
    rx_cmd = [SDRSTREAMCTL, "rx", "-s", server, "-c", str(CONFIG)]
    rx_cmd += ["--format", "cu8", "-o", "-", "-q", *extra]
    dump_cmd = [DUMP1090, "--ifile", "-", "--iformat", "UC8", "--quiet"]
    dump_cmd += ["--write-json", str(json_dir), "--write-json-every", "0.5"]
    # pylint: disable-next=consider-using-with
    rx = subprocess.Popen(rx_cmd, stdout=subprocess.PIPE, stderr=subprocess.PIPE)
    # pylint: disable-next=consider-using-with
    dump = subprocess.Popen(dump_cmd, stdin=rx.stdout, stdout=subprocess.DEVNULL)
    rx.stdout.close()
    try:
        found = decoded(json_dir, time.monotonic() + DECODE_SECONDS)
    finally:
        dump.terminate()
        dump.wait(timeout=30)
    _, err = rx.communicate(timeout=30)
    return found, rx.returncode, err.decode()


def radios(server):
    """The radios the server has open."""
    proc = subprocess.run(
        [SDRSTREAMCTL, "-s", server, "status"],
        capture_output=True,
        text=True,
        timeout=30,
        check=True,
    )
    return proc.stdout.count("radio_id:")


def check(found, status, err):
    """The aircraft as simulated, and sdrstreamctl ending cleanly when
    dump1090 closed the pipe."""
    assert found.get("flight", "").strip() == CALLSIGN, found
    assert found["lat"] == pytest.approx(LAT, abs=1e-3)
    assert found["lon"] == pytest.approx(LON, abs=1e-3)
    assert found["alt_baro"] == ALTITUDE
    assert status == 0, err


def test_unix_socket_and_ipc(server, tmp_path):
    """Control over the Unix socket, samples over ipc:// beside it."""
    unix, _ = server
    check(*run_pipeline(unix, [], tmp_path))
    deadline = time.monotonic() + 10
    while radios(unix) and time.monotonic() < deadline:
        time.sleep(0.1)
    assert radios(unix) == 0


def test_tcp_with_data_endpoint(server, tmp_path):
    """Control over TCP, samples from a fixed TCP data endpoint."""
    _, tcp = server
    data = f"tcp://127.0.0.1:{free_port()}"
    check(*run_pipeline(tcp, ["--data", data], tmp_path))


def test_squelched_and_compressed(server, tmp_path):
    """The squelch envelope the design suggests for ADS-B passes whole
    frames: dump1090 decodes a squelched, compressed stream."""
    unix, _ = server
    extra = ["--squelch=-25", "--squelch-tau", "1u", "--squelch-hold", "5u"]
    check(*run_pipeline(unix, extra + ["--compress", "zstd"], tmp_path))


RECORD_RATE = 2400000
RECORD_SAMPLES = 4 * RECORD_RATE
# Items of the squelch's noise floor window (0.5 s), passed whole.
WARM_UP = RECORD_RATE // 2


def record(server, extra, path):
    """RECORD_SAMPLES of CU8 from sdrstreamctl rx to path; its stderr."""
    proc = subprocess.run(
        [SDRSTREAMCTL, "rx", "-s", server, "-c", str(CONFIG), "--format", "cu8"]
        + ["--nsamples", str(RECORD_SAMPLES), "-o", str(path), "--raw", *extra],
        capture_output=True,
        text=True,
        timeout=120,
        check=True,
    )
    assert path.stat().st_size == 2 * RECORD_SAMPLES
    return proc.stderr


def raw_messages(path):
    """The messages dump1090 decodes from a CU8 recording, in order.
    dump1090-fa exits with status 1 at the end of an --ifile."""
    proc = subprocess.run(
        [DUMP1090, "--ifile", str(path), "--iformat", "UC8", "--raw"],
        capture_output=True,
        text=True,
        timeout=120,
        check=False,
    )
    return [line for line in proc.stdout.split() if line.startswith("*")]


def test_auto_squelch_decodes_every_frame(server, tmp_path):
    """--squelch-auto passes every frame whole: dump1090 decodes the same
    messages as from an unsquelched recording of as many samples, while
    after the floor is learnt the squelch is open for a small fraction."""
    unix, _ = server
    plain = tmp_path / "plain.cu8"
    squelched = tmp_path / "squelched.cu8"
    record(unix, [], plain)
    err = record(unix, ["--compress", "zstd", "--squelch-auto"], squelched)
    want = raw_messages(plain)
    got = raw_messages(squelched)
    # Each recording starts at its own point in the frame sequence, so
    # they can differ by the frame cut at either end.
    assert len(want) >= RECORD_SAMPLES / RECORD_RATE / 0.05 - 1, want
    assert set(got) == set(want)
    assert abs(len(got) - len(want)) <= 1, (len(got), len(want))
    data = np.fromfile(squelched, dtype=np.uint8).reshape(-1, 2)[WARM_UP:]
    open_fraction = np.count_nonzero(np.any(data != 127, axis=1)) / len(data)
    assert open_fraction < 0.01, open_fraction
    assert ", open " in err, err


def messages(json_dir):
    """Messages dump1090 has decoded from the simulated aircraft."""
    return aircraft(json_dir).get(ICAO, {}).get("messages", 0)


def wait_messages(json_dir, count, dump):
    """Wait until dump1090, still running, has decoded more than count."""
    deadline = time.monotonic() + DECODE_SECONDS
    while messages(json_dir) <= count and time.monotonic() < deadline:
        assert dump.poll() is None, "dump1090 exited"
        time.sleep(0.25)
    return messages(json_dir)


def test_server_restart(tmp_path):
    """rx --retry forever keeps dump1090 fed across a server restart."""
    sock = tmp_path / "sdrstream.sock"
    tcp = f"127.0.0.1:{free_port()}"
    proc = start_server(sock, tcp)
    json_dir = tmp_path / "json"
    json_dir.mkdir()
    rx_cmd = [SDRSTREAMCTL, "rx", "-s", f"unix:{sock}", "-c", str(CONFIG)]
    rx_cmd += ["--format", "cu8", "-o", "-", "-q", "--retry", "forever"]
    rx_cmd += ["--retry-delay", "0.2", "--retry-max-delay", "1"]
    dump_cmd = [DUMP1090, "--ifile", "-", "--iformat", "UC8", "--quiet"]
    dump_cmd += ["--write-json", str(json_dir), "--write-json-every", "0.5"]
    # pylint: disable-next=consider-using-with
    rx = subprocess.Popen(rx_cmd, stdout=subprocess.PIPE, stderr=subprocess.PIPE)
    # pylint: disable-next=consider-using-with
    dump = subprocess.Popen(dump_cmd, stdin=rx.stdout, stdout=subprocess.DEVNULL)
    rx.stdout.close()
    try:
        before = wait_messages(json_dir, 0, dump)
        assert before > 0, "nothing decoded before the restart"
        stop_server(proc)
        time.sleep(1)
        proc = start_server(sock, tcp)
        after = wait_messages(json_dir, before + 10, dump)
        assert after > before + 10, (before, after)
    finally:
        dump.terminate()
        dump.wait(timeout=30)
        stop_server(proc)
    _, err = rx.communicate(timeout=30)
    assert "retrying in" in err.decode(), err
