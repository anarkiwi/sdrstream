"""Checks of sdrstreamd driving a real radio, through sdrstreamctl and
sdrstream-zmqtool against a server that owns the radio.

Skipped unless SDRSTREAM_HW_ARGS names the device; docs/design.md lists the
other SDRSTREAM_HW_* variables.
"""

import json
import os
import shutil
import socket
import struct
import subprocess
import threading
import time
from datetime import datetime

import numpy as np
import pytest
import yaml

ARGS = os.environ.get("SDRSTREAM_HW_ARGS", "")
# Device args naming a Soapy driver are for the Soapy backend only.
DEFAULT_BACKENDS = "soapy" if "driver=" in ARGS else "uhd,soapy"
BACKENDS = [
    b.strip().lower()
    for b in os.environ.get("SDRSTREAM_HW_BACKENDS", DEFAULT_BACKENDS).split(",")
    if b.strip()
]
SOAPY_ARGS = os.environ.get("SDRSTREAM_HW_SOAPY_ARGS") or (
    ARGS if "driver=" in ARGS else f"driver=uhd,{ARGS}"
)
FREQ = float(os.environ.get("SDRSTREAM_HW_FREQ", "1e9"))
GAIN = float(os.environ.get("SDRSTREAM_HW_GAIN", "30"))
HOST = os.environ.get("SDRSTREAM_HW_HOST", "127.0.0.1")
SERVER = os.environ.get("SDRSTREAM_SERVER", "unix:/run/sdrstream/sdrstream.sock")
SDRSTREAMCTL = os.environ.get("SDRSTREAMCTL") or shutil.which("sdrstreamctl")
ZMQTOOL = os.environ.get("SDRSTREAM_ZMQTOOL") or shutil.which("sdrstream-zmqtool")
DUMP1090 = os.environ.get("DUMP1090") or shutil.which("dump1090")

RATE = float(os.environ.get("SDRSTREAM_HW_RATE", "2e6"))
TIMEOUT = 120
# The tunable range sdrstreamd reports for an RTL-SDR Blog V4.
V4_RANGE = (500e3, 1766e6)
V4_HF = 7.1e6
# rtl_tcp's tuner type for the R828D, and the R82xx gain table's size.
V4_TUNER, R82XX_GAINS = 6, 29
# A timed burst's first rx_time may trail the requested time by the radio's
# receive DSP latency: up to this many samples and microseconds.
START_LATENCY = (64, 5)

pytestmark = pytest.mark.skipif(not ARGS, reason="SDRSTREAM_HW_ARGS is not set")


def log(message):
    """A timestamped progress line on the terminal."""
    print(f"{time.strftime('%H:%M:%S')} {message}", flush=True)


def driver_args(backend):
    """The driver args for the backend."""
    return ARGS if backend == "uhd" else SOAPY_ARGS


def ctl(*args, check=True):
    """Run sdrstreamctl against the server."""
    assert SDRSTREAMCTL, "sdrstreamctl not found"
    proc = subprocess.run(
        [SDRSTREAMCTL, "-s", SERVER, *args],
        capture_output=True,
        text=True,
        timeout=TIMEOUT,
        check=False,
    )
    if check:
        assert proc.returncode == 0, proc.stderr
    return proc


def call(requests, check=True):
    """Send Requests on one session; their replies, in order."""
    assert SDRSTREAMCTL, "sdrstreamctl not found"
    proc = subprocess.run(
        [SDRSTREAMCTL, "-s", SERVER, "call", "-"],
        input=yaml.safe_dump(requests),
        capture_output=True,
        text=True,
        timeout=TIMEOUT,
        check=False,
    )
    replies = [r for r in yaml.safe_load_all(proc.stdout) if r is not None]
    if check:
        assert proc.returncode == 0, proc.stdout + proc.stderr
    return replies


def free_port():
    """A TCP port nothing is listening on."""
    with socket.socket() as sock:
        sock.bind(("127.0.0.1", 0))
        return sock.getsockname()[1]


def radio_open(backend, radio_id, rate=RATE, **extra):
    """A PERSISTENT RadioOpen request for channel 0."""
    return {
        "radio_open": {
            "radio_id": radio_id,
            "backend": backend.upper(),
            "driver_args": driver_args(backend),
            "lifetime": "PERSISTENT",
            "channels": [{"channel": 0, "freq": FREQ, "rate": rate, "gain": GAIN}],
            **extra,
        }
    }


def radio_info(radio_id):
    """The radio's RadioInfoReply."""
    proc = ctl("radio", "info", "-r", radio_id)
    return yaml.safe_load(proc.stdout)["radio_info"]


def rx_cmd(backend, *args):
    """sdrstreamctl rx on the backend's radio."""
    common = ["--driver-args", driver_args(backend), "--gain", str(GAIN)]
    return [SDRSTREAMCTL, "-s", SERVER, "rx", "--backend", backend, *common, *args]


def run_rx(backend, *args):
    """Run sdrstreamctl rx to completion."""
    return subprocess.run(
        rx_cmd(backend, *args),
        capture_output=True,
        text=True,
        timeout=TIMEOUT,
        check=False,
    )


def last_line(err):
    """The last progress line sdrstreamctl rx drew."""
    return err.replace("\x1b[K", "").replace("\r", "\n").strip().splitlines()[-1]


def progress_fields(err):
    """The "name value" fields of sdrstreamctl's last progress line."""
    fields = {}
    for part in last_line(err).split("[", 1)[1].rstrip("]").split(","):
        key, _, value = part.strip().partition(" ")
        fields[key] = value
    return fields


def progress_counts(err):
    """errors and dropped from sdrstreamctl rx's last progress line."""
    fields = progress_fields(err)
    return int(fields["errors"]), float(fields["dropped"])


def load_sigmf(base):
    """The metadata and the cs16 samples as complex64."""
    meta = json.loads(base.with_suffix(".sigmf-meta").read_text())
    raw = np.fromfile(base.with_suffix(".sigmf-data"), dtype=np.int16)
    return meta, raw[0::2].astype(np.float32) + 1j * raw[1::2].astype(np.float32)


def tag_value(value):
    """A zmqtool JSON tag value as Python."""
    if value["type"] == "tuple":
        return [tag_value(v) for v in value["value"]]
    return value.get("value")


def time_ns(value):
    """An rx_time tuple (seconds, fraction) in nanoseconds."""
    secs, frac = tag_value(value)
    return int(secs) * 1_000_000_000 + round(frac * 1e9)


@pytest.fixture(name="backend", params=BACKENDS)
def fixture_backend(request):
    """Each backend under test."""
    return request.param


DEVICE_INFO = {}


@pytest.fixture(name="info")
def fixture_info(backend):
    """The backend's RadioInfoReply for the device, from a radio opened and
    closed once per backend."""
    if backend not in DEVICE_INFO:
        radio_id = f"hw-{backend}-info-{os.getpid()}"
        call([radio_open(backend, radio_id)])
        try:
            DEVICE_INFO[backend] = radio_info(radio_id)
        finally:
            ctl("radio", "close", "-r", radio_id, check=False)
        log(f"{backend}: {DEVICE_INFO[backend].get('hardware_key')}")
    return DEVICE_INFO[backend]


def require(info, *capabilities):
    """Skip unless the device has the capabilities."""
    caps = info.get("capabilities", {})
    missing = [c for c in capabilities if not caps.get(c)]
    if missing:
        pytest.skip(f"no {', '.join(missing)}")


@pytest.fixture(name="v4")
def fixture_v4(info):
    """Skip unless the device identifies as an RTL-SDR Blog V4."""
    if info.get("hardware_info", {}).get("model") != "RTL-SDR Blog V4":
        pytest.skip("not an RTL-SDR Blog V4")
    return info


@pytest.fixture(name="radio_id")
def fixture_radio_id(backend, request):
    """A radio id for the test, closed afterwards."""
    radio_id = f"hw-{backend}-{request.node.originalname}-{os.getpid()}"
    log(f"{request.node.name}: radio {radio_id}")
    yield radio_id
    ctl("radio", "close", "-r", radio_id, check=False)


def test_enumerate(backend):
    """The server finds the device on the backend."""
    filt = driver_args(backend)
    proc = ctl("devices", "--backend", backend, "--filter", filt)
    devices = (yaml.safe_load(proc.stdout) or {}).get("devices", [])
    log(f"{backend}: {len(devices)} devices for {filt}")
    assert devices, proc.stdout
    assert {d["backend"] for d in devices} == {backend.upper()}


def test_rx_sigmf(backend, tmp_path):
    """A short capture to SigMF has no errors or drops and a non-zero
    signal."""
    base = tmp_path / "capture"
    proc = run_rx(
        backend,
        *("--freq", str(FREQ), "--rate", str(RATE), "--format", "cs16"),
        *("--duration", "1", "-o", str(base)),
    )
    assert proc.returncode == 0, proc.stderr
    assert progress_counts(proc.stderr) == (0, 0), proc.stderr
    meta, samples = load_sigmf(base)
    rms = float(np.sqrt(np.mean(np.abs(samples) ** 2)))
    log(f"{backend}: {len(samples)} samples, rms {rms:.1f}")
    assert len(samples) == int(RATE)
    assert meta["global"]["core:sample_rate"] == RATE
    assert not meta.get("annotations"), meta["annotations"]
    assert len(meta["captures"]) == 1, meta["captures"]
    assert rms > 0
    assert np.count_nonzero(samples) > len(samples) // 2


def test_rx_start_at(backend, info, tmp_path):
    """A device-timed start one second ahead."""
    require(info, "timed_streams")
    base = tmp_path / "timed"
    before = time.time()
    proc = run_rx(
        backend,
        *("--freq", str(FREQ), "--rate", str(RATE), "--format", "cs16"),
        *("--duration", "0.25", "--start-at", "+1", "-o", str(base)),
    )
    assert proc.returncode == 0, proc.stderr
    assert progress_counts(proc.stderr) == (0, 0), proc.stderr
    meta, samples = load_sigmf(base)
    assert len(samples) == int(RATE / 4)
    start = datetime.fromisoformat(meta["captures"][0]["core:datetime"]).timestamp()
    log(f"{backend}: first sample {start - before:.3f} s after the command")
    assert before + 1 <= start <= time.time()


def chained_burst_requests(radio_id, sizes):
    """A timed chain of two bursts, a device barrier and an untimed burst."""

    def burst(mode, num_samples):
        return {
            "radio_id": radio_id,
            "mode": mode,
            "num_samples": num_samples,
        }

    return [
        {
            "id": 1,
            "at": {"clock": "DEVICE", "rel_ns": 1_000_000_000},
            "stream_command": burst("NUM_SAMPS_AND_MORE", sizes[0]),
        },
        {"id": 2, "stream_command": burst("NUM_SAMPS_AND_DONE", sizes[1])},
        {"id": 3, "barrier": {"radio_id": radio_id, "level": "DEVICE"}},
        {"id": 4, "stream_command": burst("NUM_SAMPS_AND_DONE", sizes[2])},
    ]


def split_bursts(messages):
    """Bursts as {start, n, tags by offset}, split at rx_eob, checking the
    items of each burst are contiguous."""
    bursts = []
    current = None
    for msg in messages:
        tags = {}
        for tag in msg["tags"]:
            tags.setdefault(tag["offset"], {})[tag["key"]] = tag["value"]
        if current is None and msg["n"]:
            current = {"start": msg["offset"], "n": 0, "tags": {}}
        if current is None:
            continue
        if msg["n"]:
            assert msg["offset"] == current["start"] + current["n"], msg
        current["n"] += msg["n"]
        current["tags"].update(tags)
        if any("rx_eob" in t for t in tags.values()):
            bursts.append(current)
            current = None
    if current is not None:
        bursts.append(current)
    return bursts


def check_burst(burst, n):
    """One burst of n items: rx_time at its start, rx_eob on its last item
    only, no errors. Returns its time."""
    tags = burst["tags"]
    assert burst["n"] == n, burst["n"]
    eobs = [off for off, t in tags.items() if "rx_eob" in t]
    assert eobs == [burst["start"] + n - 1], eobs
    times = {off: time_ns(t["rx_time"]) for off, t in tags.items() if "rx_time" in t}
    assert list(times) == [burst["start"]], times
    assert not [t for t in tags.values() if "rx_error" in t], tags
    return time_ns(tags[burst["start"]]["rx_time"])


def open_zmq_radio(backend, radio_id, port):
    """A MANUAL radio with a started, tagged cs16 PUSH stream on the port;
    the channel rate."""
    replies = call(
        [
            radio_open(backend, radio_id, rx_mode="MANUAL"),
            {
                "stream_create": {
                    "stream_id": radio_id,
                    "radio_id": radio_id,
                    "lifetime": "PERSISTENT",
                    "wire_format": "CS16",
                    "zmq": {
                        "socket": "PUSH",
                        "endpoints": [f"tcp://*:{port}"],
                        "tags": True,
                    },
                }
            },
            {"stream_start": {"stream_id": radio_id}},
        ]
    )
    return float(replies[0]["configure"]["state"][0]["rate"])


def bursts_while(port, items, requests):
    """Send requests while sdrstream-zmqtool reads items from a tagged cs16
    PUSH stream; the replies and the messages read."""
    # pylint: disable-next=consider-using-with
    sub = subprocess.Popen(
        [ZMQTOOL, "sub", f"tcp://{HOST}:{port}", "--socket", "pull", "--tags"]
        + ["--format", "cs16", "--items", str(items), "--timeout-ms", "10000"],
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        text=True,
    )
    time.sleep(0.5)
    replies = call(requests)
    out, err = sub.communicate(timeout=TIMEOUT)
    assert sub.returncode == 0, err
    return replies, [json.loads(line) for line in out.splitlines()]


def check_chain(backend, bursts, sizes, start_ns, rate):
    """The chained bursts as one burst starting at start_ns, then the
    untimed burst after it."""
    assert len(bursts) == 2, [(b["start"], b["n"]) for b in bursts]
    first = check_burst(bursts[0], sizes[0] + sizes[1])
    second = check_burst(bursts[1], sizes[2])
    late_ns = first - start_ns
    samples = late_ns * rate / 1e9
    log(f"{backend}: first rx_time {late_ns} ns ({samples:.1f} samples) late")
    assert 0 <= late_ns <= START_LATENCY[0] * 1e9 / rate + START_LATENCY[1] * 1e3
    follows_ns = first + (sizes[0] + sizes[1]) * 1e9 / rate
    log(f"{backend}: untimed burst {second - follows_ns:.0f} ns after the chain")
    assert second >= follows_ns - 0.5e9 / rate


def test_chained_bursts(backend, info, radio_id):
    """A timed NUM_SAMPS_AND_MORE chained to a NUM_SAMPS_AND_DONE arrives as
    one contiguous burst at the requested time, a device barrier after them
    returns before that time, and an untimed burst queued meanwhile follows."""
    require(info, "chained_bursts", "timed_streams", "device_barrier")
    assert ZMQTOOL, "sdrstream-zmqtool not found"
    port = free_port()
    rate = open_zmq_radio(backend, radio_id, port)
    sizes = (20000, 20000, 5000)
    replies, messages = bursts_while(
        port, sum(sizes), chained_burst_requests(radio_id, sizes)
    )
    assert replies[0]["execution"]["mode"] == "DEVICE_TIMED"
    start_ns = replies[0]["execution"]["device_time_ns"]
    barrier = replies[2]["barrier"]
    log(f"{backend}: start {start_ns}, barrier {barrier}")
    assert barrier["reached"] == "DEVICE"
    assert barrier["device_time_ns"] < start_ns

    check_chain(backend, split_bursts(messages), sizes, start_ns, rate)


def test_property(backend, info, radio_id):
    """Property tree GET and LIST where the device has one, else
    UNSUPPORTED."""

    def access(op, name):
        return {
            "driver_access": {
                "radio_id": radio_id,
                "kind": "PROPERTY",
                "op": op,
                "name": name,
            }
        }

    replies = call(
        [
            radio_open(backend, radio_id),
            access("LIST", "/mboards/0"),
            access("GET", "/mboards/0/name"),
        ],
        check=False,
    )
    assert "configure" in replies[0], replies[0]
    if not info.get("capabilities", {}).get("property_tree"):
        assert replies[1]["error"]["code"] == "UNSUPPORTED", replies[1]
        return
    names = replies[1]["driver_access"]["names"]
    name = replies[2]["driver_access"]["value"]["s"]
    log(f"{backend}: /mboards/0 has {len(names)} children; name {name}")
    assert "name" in names
    assert name


class RtlTcpReader(threading.Thread):
    """Reads an rtl_tcp connection, counting sample bytes."""

    def __init__(self, sock):
        super().__init__(daemon=True)
        self.sock = sock
        self.count = 0
        self.lock = threading.Lock()

    def run(self):
        while True:
            try:
                data = self.sock.recv(1 << 16)
            except OSError:
                return
            if not data:
                return
            with self.lock:
                self.count += len(data)

    def total(self):
        """Bytes read so far."""
        with self.lock:
            return self.count


def read_header(sock):
    """The rtl_tcp header: magic, tuner type, gain count."""
    header = b""
    while len(header) < 12:
        chunk = sock.recv(12 - len(header))
        assert chunk, "connection closed"
        header += chunk
    return struct.unpack(">4sII", header)


def open_rtltcp(backend, radio_id):
    """A radio with a started rtl_tcp stream; its port."""
    port = free_port()
    call(
        [
            radio_open(backend, radio_id, rate=2.4e6),
            {
                "stream_create": {
                    "stream_id": radio_id,
                    "radio_id": radio_id,
                    "lifetime": "PERSISTENT",
                    "rtltcp": {"listen": f"0.0.0.0:{port}", "allow_control": True},
                }
            },
            {"stream_start": {"stream_id": radio_id}},
        ]
    )
    return port


def test_rtltcp(backend, radio_id):
    """rtl_tcp: the header, samples at the configured rate and set_freq applied."""
    port = open_rtltcp(backend, radio_id)
    with socket.create_connection((HOST, port), timeout=10) as sock:
        magic, tuner, gains = read_header(sock)
        log(f"{backend}: rtl_tcp header {magic!r} tuner {tuner} gains {gains}")
        assert magic == b"RTL0"
        reader = RtlTcpReader(sock)
        reader.start()
        time.sleep(1)
        begin, start = reader.total(), time.monotonic()
        time.sleep(3)
        rate = (reader.total() - begin) / 2 / (time.monotonic() - start)
        log(f"{backend}: rtl_tcp {rate / 1e6:.3f} Msps")
        assert rate == pytest.approx(2.4e6, rel=0.02)
        new_freq = int(FREQ + 1e6)
        sock.sendall(struct.pack(">BI", 0x01, new_freq))
        time.sleep(1)
        state = radio_info(radio_id)["state"]
        freq = [float(s["freq"]) for s in state if s.get("direction", "RX") == "RX"][0]
        log(f"{backend}: set_freq {new_freq}: radio at {freq}")
        assert freq == pytest.approx(new_freq, abs=1e3)
        assert reader.is_alive()


def test_dump1090_pipe(backend):
    """rx at 1090 MHz piped into dump1090, with no samples dropped."""
    assert DUMP1090, "dump1090 not found"
    # pylint: disable-next=consider-using-with
    rx = subprocess.Popen(
        rx_cmd(backend, "--freq", "1090M", "--rate", "2.4M", "--format", "cu8")
        + ["--duration", "5", "-o", "-"],
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
    )
    # pylint: disable-next=consider-using-with
    dump = subprocess.Popen(
        [DUMP1090, "--ifile", "-", "--iformat", "UC8", "--quiet"],
        stdin=rx.stdout,
        stdout=subprocess.DEVNULL,
    )
    rx.stdout.close()
    _, err = rx.communicate(timeout=TIMEOUT)
    # dump1090-fa exits 1 at the end of any input file; a signal is a crash.
    assert dump.wait(timeout=TIMEOUT) >= 0
    err = err.decode()
    assert rx.returncode == 0, err
    log(f"{backend}: {last_line(err)}")
    assert progress_counts(err) == (0, 0), err
    assert "100%" in err


# Transmit checks use the minimum gain, an ISM frequency and short bursts.
TX_FREQ = "433.92M"
TX_RATE = 1e6
TX_SAMPLES = 40000


def tx_cmd(backend, *args):
    """sdrstreamctl tx on the backend's radio."""
    return [
        SDRSTREAMCTL,
        "-s",
        SERVER,
        "tx",
        "--backend",
        backend,
        "--driver-args",
        driver_args(backend),
        "--freq",
        TX_FREQ,
        "--rate",
        str(TX_RATE),
        "--gain",
        "0",
        *args,
    ]


def tone_cs16(n):
    """n samples of a low level tone, cs16 bytes."""
    k = np.arange(n)
    iq = 0.1 * np.exp(2j * np.pi * 10e3 * k / TX_RATE)
    out = np.empty(2 * n, dtype=np.int16)
    out[0::2] = np.round(iq.real * 32767)
    out[1::2] = np.round(iq.imag * 32767)
    return out.tobytes()


def tx_counts(err):
    """underflows and late from sdrstreamctl tx's last progress line."""
    fields = progress_fields(err)
    return int(fields["underflows"]), int(fields["late"])


def run_tx_burst(backend, tmp_path, *args):
    """Transmit one TX_SAMPLES burst from a raw file."""
    path = tmp_path / "burst.cs16"
    path.write_bytes(tone_cs16(TX_SAMPLES))
    proc = subprocess.run(
        tx_cmd(backend, "-i", str(path), "--raw", "--format", "cs16", "--burst")
        + list(args),
        capture_output=True,
        text=True,
        timeout=TIMEOUT,
        check=False,
    )
    log(f"{backend}: {last_line(proc.stderr)}")
    return proc


def require_tx(info, *capabilities):
    """Skip unless the device transmits and has the capabilities."""
    if not any(c.get("direction") == "TX" for c in info.get("channels", [])):
        pytest.skip("no TX channel")
    require(info, *capabilities)


def test_tx_timed_burst(backend, info, tmp_path):
    """A device-timed burst is acknowledged with no underflow."""
    require_tx(info, "timed_streams")
    proc = run_tx_burst(backend, tmp_path, "--start-at", "+0.5", "--strict")
    assert proc.returncode == 0, proc.stderr
    assert "acknowledged before the timeout" not in proc.stderr, proc.stderr
    assert tx_counts(proc.stderr) == (0, 0), proc.stderr


def test_tx_late_burst(backend, info, tmp_path):
    """A burst timed at the moment the stream started is reported late
    (once per late packet on some radios), and not acknowledged."""
    require_tx(info, "timed_streams")
    proc = run_tx_burst(backend, tmp_path, "--start-at", "+0")
    assert proc.returncode == 0, proc.stderr
    assert tx_counts(proc.stderr)[1] >= 1, proc.stderr


def tx_streaming():
    """Whether the server has a started transmit stream."""
    status = yaml.safe_load(ctl("status").stdout) or {}
    return any(
        s.get("direction") == "TX" and s.get("state") == "STARTED"
        for s in status.get("streams", [])
    )


def test_tx_underflow(backend, info):
    """A continuous stream starved between two pieces underflows."""
    require_tx(info)
    piece = tone_cs16(10000)
    # pylint: disable-next=consider-using-with
    tx = subprocess.Popen(
        tx_cmd(backend, "-i", "-", "--format", "cs16"),
        stdin=subprocess.PIPE,
        stderr=subprocess.PIPE,
        text=False,
    )
    # Once its stream has started, so the pause falls within the stream.
    deadline = time.monotonic() + TIMEOUT
    while not tx_streaming() and time.monotonic() < deadline:
        assert tx.poll() is None, tx.stderr.read().decode()
        time.sleep(0.1)
    tx.stdin.write(piece)
    tx.stdin.flush()
    time.sleep(0.5)
    tx.stdin.write(piece)
    tx.stdin.close()
    err = tx.stderr.read().decode()
    assert tx.wait(timeout=TIMEOUT) == 0, err
    log(f"{backend}: {last_line(err)}")
    assert tx_counts(err)[0] >= 1, err


def test_v4_identity(v4):
    """A Blog V4 reports the R828D and its tunable range, HF included."""
    ranges = v4["channels"][0]["freq_ranges"]
    log(f"V4: {v4['hardware_info']}, ranges {ranges}")
    assert v4["hardware_key"] == "R828D"
    assert [(float(r["min"]), float(r["max"])) for r in ranges] == [V4_RANGE]


def test_v4_rtltcp_header(backend, v4, radio_id):
    """A Blog V4's rtl_tcp header advertises the R828D and the R82xx gains."""
    assert v4
    port = open_rtltcp(backend, radio_id)
    with socket.create_connection((HOST, port), timeout=10) as sock:
        magic, tuner, gains = read_header(sock)
    log(f"V4: rtl_tcp header {magic!r} tuner {tuner} gains {gains}")
    assert (magic, tuner, gains) == (b"RTL0", V4_TUNER, R82XX_GAINS)


@pytest.mark.parametrize("freq", [1090e6, V4_HF], ids=["1090M", "hf"])
def test_v4_rx(backend, v4, freq, tmp_path):
    """A Blog V4 receives with no errors or drops at 1090 MHz and at HF
    through its upconverter."""
    assert v4
    base = tmp_path / "v4"
    proc = run_rx(
        backend,
        *("--freq", str(freq), "--rate", "2.4e6", "--format", "cs16"),
        *("--duration", "2", "-o", str(base)),
    )
    assert proc.returncode == 0, proc.stderr
    log(f"V4 {freq / 1e6} MHz: {last_line(proc.stderr)}")
    assert progress_counts(proc.stderr) == (0, 0), proc.stderr
    meta, samples = load_sigmf(base)
    assert len(samples) == int(2 * 2.4e6)
    assert meta["captures"][0]["core:frequency"] == pytest.approx(freq, abs=1)
    assert np.count_nonzero(samples) > len(samples) // 2


def test_v4_biastee(backend, v4, radio_id):
    """A Blog V4's bias tee setting reads back what was set, and is left
    off."""
    assert v4

    def biastee(value):
        return {
            "driver_access": {
                "radio_id": radio_id,
                "kind": "SETTING",
                "op": "SET",
                "name": "biastee",
                "value": {"s": value},
            }
        }

    replies = call([radio_open(backend, radio_id), biastee("true"), biastee("false")])
    values = [r["driver_access"]["value"]["s"] for r in replies[1:]]
    log(f"V4: biastee read back {values}")
    assert values == ["true", "false"]
