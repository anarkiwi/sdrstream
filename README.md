# sdrstream

`sdrstreamd` owns SDRs (RTL-SDR, bladeRF, USRP and other SoapySDR or UHD
devices) and streams samples between them and the network. Clients control
it over gRPC, on TCP or a Unix domain socket, through one bidirectional
session per client that carries ordered, optionally device-timed commands and
unsolicited events. Samples move over ZeroMQ, compatible with GNU Radio's
ZeroMQ blocks and tags or zstd-compressed per message, or rtl_tcp. A
receive stream can be gated by a power squelch equivalent to GNU Radio's
`pwr_squelch_cc`, with its tags, optionally relative to an estimated noise
floor and opening ahead of what triggers it.
`sdrstreamctl` is the command line client, with built-in recording and
transmitting to and from SigMF.

## Images

| image | contents |
|---|---|
| `sdrstream` | `sdrstreamd`, SoapySDR with RTL-SDR, bladeRF and UHD modules, UHD |
| `sdrstreamctl` | `sdrstreamctl` only, no driver libraries |

Published for `linux/amd64` and `linux/arm64` as `anarkiwi/sdrstream` and
`anarkiwi/sdrstreamctl`: `latest` follows `main`, `X.Y.Z` and `X.Y` follow
`vX.Y.Z` release tags. The examples below use the short local names; use the
published names or tag them locally
(`docker tag anarkiwi/sdrstream sdrstream`).

Vendor firmware is not included. Mount a directory at `/vendor`:
`uhd/images` (UHD FPGA and firmware images), `bladerf/` (FPGA images),
`soapy/` (extra SoapySDR modules). To fetch UHD images, e.g. for B2xx:

```bash
docker run --rm -v "$PWD/vendor:/vendor" --entrypoint uhd_images_downloader \
    sdrstream -t b2xx -i /vendor/uhd/images
```

## Quick start

Server, on the host with the radio:

```bash
docker run -d --name sdrstream --device /dev/bus/usb \
    -v "$PWD/vendor:/vendor:ro" -v /run/sdrstream:/run/sdrstream \
    -p 50051:50051 -p 5600:5600 sdrstream
```

For an RTL-SDR that may be unplugged or powered down and come back, replace
`--device /dev/bus/usb` with `-v /dev/bus/usb:/dev/bus/usb
--device-cgroup-rule 'c 189:* rmw'` ([RTL-SDR notes](docs/design.md#rtl-sdr)).

It listens for gRPC on `0.0.0.0:50051` and `unix:///run/sdrstream/sdrstream.sock`.
The socket is mode `0660`, owned by the container's root; for other host
users add `--unix-mode 0666`, or `--unix-group GID` for a group they are
in (arguments after the image replace the default ones, so repeat
`--listen 0.0.0.0:50051 --unix /run/sdrstream/sdrstream.sock`).

Radio config (`adsb.yaml`), with the fields of `RadioOpen`:

```yaml
radio_id: adsb
backend: SOAPY
driver_args: driver=rtlsdr
channels:
  - channel: 0
    freq: 1090000000
    rate: 2400000
    gain: 49.6
```

`backend: UHD` drives a USRP through UHD directly (`driver_args` such as
`type=b200`), adding PPS timing and property tree access.

Client (`-s` is `host:port` or `unix:/path`; `SDRSTREAM_SERVER` sets the
default):

```bash
alias sdrstreamctl='docker run --rm -i -v "$PWD:/work" -w /work sdrstreamctl'

sdrstreamctl -s radio-host:50051 devices --filter driver=rtlsdr
sdrstreamctl -s radio-host:50051 status
sdrstreamctl -s radio-host:50051 events

# ADS-B into dump1090, reconnecting whenever the radio host comes back;
# the radio is released when dump1090 exits
sdrstreamctl -s radio-host:50051 rx -c adsb.yaml --format cu8 \
    --data tcp://radio-host:5600 --retry forever -o - -q \
  | dump1090 --ifile - --iformat UC8 --write-json /dev/shm

# each ZeroMQ message zstd-compressed, for a slow link
sdrstreamctl -s radio-host:50051 rx -c adsb.yaml --format cu8 --compress zstd \
    --data tcp://radio-host:5600 -o - -q | dump1090 --ifile - --iformat UC8

# only whole ADS-B frames, zero between, compressed: a squelch 7 dB above
# the estimated noise floor, opening ahead of each frame
sdrstreamctl -s radio-host:50051 rx -c adsb.yaml --format cu8 --compress zstd \
    --squelch-auto --data tcp://radio-host:5600 -o - -q \
  | dump1090 --ifile - --iformat UC8

# 10 s to capture.sigmf-data / capture.sigmf-meta, starting 2 s ahead
sdrstreamctl -s radio-host:50051 rx -c adsb.yaml --format cs16 \
    --duration 10 --start-at +2 -o capture

# transmit capture.sigmf-* three times, as bursts 0.5 s apart from 1 s ahead
sdrstreamctl -s radio-host:50051 tx -c b210.yaml -i capture --gain 0 \
    --repeat 3 --burst --gap 0.5 --start-at +1

# raw cs16 samples from stdin
cat iq.cs16 | sdrstreamctl -s radio-host:50051 tx -c b210.yaml -i - --format cs16

# radios and streams that outlive the command
sdrstreamctl -s radio-host:50051 radio open -c adsb.yaml
sdrstreamctl -s radio-host:50051 radio configure -r adsb --gain 40
sdrstreamctl -s radio-host:50051 tune -r adsb 1090.5M --at +1
sdrstreamctl -s radio-host:50051 stream create s1 -r adsb --format cu8 --rtltcp 0.0.0.0:1234 --allow-control
sdrstreamctl -s radio-host:50051 stream start s1
sdrstreamctl -s radio-host:50051 setting list -r adsb
sdrstreamctl -s radio-host:50051 time get -r adsb
sdrstreamctl -s radio-host:50051 seq run sequence.yaml
sdrstreamctl -s radio-host:50051 pending list
sdrstreamctl -s radio-host:50051 radio close -r adsb
sdrstreamctl -s radio-host:50051 call requests.yaml   # send Requests in order, print Replies
```

Command line flags (`--freq`, `--rate`, `--gain`, `--antenna`, `--channel`,
`--setting key=value`, ...) override the config. `requests.yaml` holds one or
more `Request` messages in YAML, e.g.:

```yaml
- id: 1
  barrier: {scope: SESSION, level: ISSUED}
- id: 2
  list_pending: {}
```

The [design](docs/design.md#examples) has worked examples: dump1090 reading
a remote RTL-SDR, recording to and transmitting from SigMF, and a
synchronized two-channel start.

## Build and test

Everything builds in Docker (Alpine, `linux/amd64` and `linux/arm64`):

```bash
docker buildx build --target check .                       # build and run tests
docker buildx build --target coverage .                    # tests with line coverage gate
docker buildx build --target grcompat .                    # GNU Radio and gr-osmosdr compatibility
docker buildx build --target dump1090 .                    # dump1090 decoding sdrstreamctl rx
docker buildx build --target sdrstream -t sdrstream --load .
docker buildx build --target sdrstreamctl -t sdrstreamctl --load .
tools/hw-check.sh --args type=b200 --backends uhd,soapy   # an attached radio
```

Tests run against `soapy_sim`, a SoapySDR module (`driver=sdrstream_sim`)
simulating a timed multi-channel radio, with a tone or (`signal=adsb`)
Mode S extended squitters, and the UHD backend against a fake USRP.

## Documentation

- [docs/design.md](docs/design.md): architecture, control API, data plane,
  `sdrstreamctl` and worked examples
- [proto/sdrstream/v1/sdrstream.proto](proto/sdrstream/v1/sdrstream.proto): the gRPC API
- [docs/release.md](docs/release.md): image publishing and releases
