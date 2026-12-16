# sdrstream

`sdrstreamd` owns SDRs (RTL-SDR, bladeRF, USRP and other SoapySDR or UHD
devices) and streams samples between them and the network. Clients control
it over gRPC, on TCP or a Unix domain socket, through one bidirectional
session per client that carries ordered, optionally device-timed commands and
unsolicited events. Samples move over ZeroMQ, compatible with GNU Radio's
ZeroMQ blocks and tags, or rtl_tcp. `sdrstreamctl` is the command line
client, with built-in recording and transmitting to and from SigMF.

## Images

| image | contents |
|---|---|
| `sdrstream` | `sdrstreamd`, SoapySDR with RTL-SDR, bladeRF and UHD modules, UHD |
| `sdrstreamctl` | `sdrstreamctl` only, no driver libraries |

Vendor firmware is not included. Mount a directory at `/vendor`:
`uhd/images` (UHD FPGA and firmware images), `bladerf/` (FPGA images),
`soapy/` (extra SoapySDR modules).

## Quick start

Server, on the host with the radio:

```bash
docker run -d --name sdrstream --device /dev/bus/usb \
    -v "$PWD/vendor:/vendor:ro" -v /run/sdrstream:/run/sdrstream \
    -p 50051:50051 -p 5600:5600 sdrstream
```

It listens for gRPC on `0.0.0.0:50051` and `unix:///run/sdrstream/sdrstream.sock`.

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

Client:

```bash
alias sdrstreamctl='docker run --rm -i -v "$PWD:/work" -w /work sdrstreamctl'

sdrstreamctl -s radio-host:50051 devices --filter driver=rtlsdr
sdrstreamctl -s radio-host:50051 status
sdrstreamctl -s radio-host:50051 events
sdrstreamctl -s radio-host:50051 call requests.yaml   # send Requests in order, print Replies
```

`requests.yaml` holds one or more `Request` messages in YAML, e.g.:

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
docker buildx build --target sdrstream -t sdrstream --load .
docker buildx build --target sdrstreamctl -t sdrstreamctl --load .
```

Tests run against `soapy_sim`, a SoapySDR module (`driver=sdrstream_sim`)
simulating a timed multi-channel radio.

## Documentation

- [docs/design.md](docs/design.md): architecture, control API, data plane,
  `sdrstreamctl` and worked examples
- [proto/sdrstream/v1/sdrstream.proto](proto/sdrstream/v1/sdrstream.proto): the gRPC API
