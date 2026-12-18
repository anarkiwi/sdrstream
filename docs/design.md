# sdrstream design

sdrstream streams samples between SDRs and the network. `sdrstreamd` owns
the radios exclusively and runs in a container; clients control it over gRPC
and move samples over ZeroMQ (GNU Radio compatible) or rtl_tcp.
`sdrstreamctl` is the command line client, in its own lighter image.

## Components

```
 sdrstreamctl / application ── gRPC: tcp :50051, unix:///run/sdrstream/sdrstream.sock ─┐
                                                                                       ▼
 ┌───────────────────────── sdrstreamd ───────────────────────────────────────────────┐
 │ Session service ─► per-radio ordered executor ─► Scheduler (host / device timed)   │
 │        ▲ notices            │                                                       │
 │        └── EventBus ◄───────┤                                                       │
 │                             ▼                                                       │
 │ Radio[id] ── Device backend (Soapy | UHD)                                           │
 │   ├─ RX reader: one driver streamer, N channels ─► ring buffers ─► sinks             │
 │   │     sinks: ZMQ PUB/PUSH (tagged or raw) │ rtl_tcp server                         │
 │   ├─ TX writer ◄─ ZMQ PULL/SUB (tx_time, tx_sob, tx_eob)                             │
 │   └─ Driver access: settings, property tree, registers, GPIO, sensors                │
 └────────────────────────────────────────────────────────────────────────────────────┘
 data: tcp:// or ipc:// (ZeroMQ over a Unix socket)
```

| piece | what |
|---|---|
| `sdrstreamd` | the server; image `sdrstream` |
| `sdrstreamctl` | the CLI; image `sdrstreamctl`, no driver libraries |
| `libsdrstream-client` | C++ client library the CLI is built on, for applications and GNU Radio blocks |
| `soapy_sim` | a SoapySDR module simulating a radio, for tests |

Nothing links GNU Radio. The ZeroMQ framing and PMT tag serialization are
implemented here and tested against stock GNU Radio.

## Backends

All backends implement one `Device` interface and report `Capabilities`.

- **Soapy** (default): RTL-SDR, bladeRF, UHD and any other SoapySDR module.
  Timed and chained bursts map to `activateStream` flags where the module
  supports them.
- **UHD** (`backend: UHD`): `multi_usrp` directly, for exact stream modes,
  timed commands, PPS, blocking time readback and the property tree.

### Soapy capabilities

The Soapy API reports hardware time, sensors, GPIO banks and register
interfaces, but not whether a module honours command time, chained bursts or
orders a time read behind earlier commands. Those come from a table keyed by
the module: the `driver=` key of the radio's `driver_args`, else the
device's driver key (SoapyUHD reports the USRP type there, e.g. `b200`):

| capability | from |
|---|---|
| `hardware_time`, `timed_streams` | `hasHardwareTime()` and the driver table |
| `timed_commands` | hardware time and the driver table |
| `chained_bursts` | the driver table |
| `device_barrier` | hardware time and the driver table |
| `registers`, `gpio`, `sensors` | the module lists any |
| `pps`, `property_tree` | no (UHD backend) |

| module | hardware time | timed commands | chained bursts | device barrier |
|---|---|---|---|---|
| `uhd` | yes | yes | yes | yes |
| `sdrstream_sim` | yes | yes | yes | yes |
| `rtlsdr` | no | no | no | no |
| any other | yes | no | no | no |

"Hardware time" yes means the module's `hasHardwareTime()` is believed.
SoapyRTLSDR's is derived from a sample counter, not a device clock, so its
read timestamps are ignored and samples are stamped with host time.

Timed commands set `setHardwareTime(t, "CMD")` around the driver calls.
Stream commands map to `activateStream` (`START_CONTINUOUS`: no element
count; `NUM_SAMPS_AND_DONE`: count with `END_BURST`; `NUM_SAMPS_AND_MORE`:
count without) and `deactivateStream` (`FINISH`: `END_BURST`; `STOP`), with
`HAS_TIME` when device timed. Reads map `SOAPY_SDR_OVERFLOW`,
`SOAPY_SDR_TIME_ERROR` and `SOAPY_SDR_STREAM_ERROR` to `rx_error` kinds
`overflow`, `late` and `broken_chain`. Driver access `SETTING` names must be
listed by `getSettingInfo`; `PROPERTY` is `UNSUPPORTED`.

Transmit writes map burst flags to `writeStream` flags (`HAS_TIME` with the
time on a burst's first write, `END_BURST` on its last), and
`readStreamStatus` to transmit reports: 0 with `END_BURST` is a burst
acknowledgement, `SOAPY_SDR_UNDERFLOW` an underflow, `SOAPY_SDR_TIME_ERROR`
a late burst, `SOAPY_SDR_CORRUPTION` a sequence error, other errors
`other`; a module that returns `SOAPY_SDR_NOT_SUPPORTED` gives no reports.

### RTL-SDR

RTL2832U dongles go through SoapyRTLSDR (`driver=rtlsdr`) and librtlsdr,
which the image ships at 2.0.2 or later, the release that supports the
RTL-SDR Blog V4 (its build and image stages fail on an older one).

- Supported: any dongle librtlsdr knows (R820T, R828D, E4000, FC0012,
  FC0013, FC2580 tuners), including the RTL-SDR Blog V4 (USB `0bda:2838`,
  manufacturer `RTLSDRBlog`, product `Blog V4`, R828D tuner).
- Identification: the USB strings are read through librtlsdr for the
  device index SoapyRTLSDR opened, and matched exactly against a table of
  models whose range differs from what SoapyRTLSDR reports for the tuner.
  `radio info` adds `manufacturer`, `product`, `serial` and, for a known
  model, `model` to `hardware_info`. For the Blog V4 (`model: RTL-SDR Blog
  V4`) the RX frequency range is 0.5 to 1766 MHz.
- HF on the Blog V4: below 28.8 MHz tune the wanted frequency directly;
  librtlsdr switches in the upconverter and filters. Direct sampling is not
  used for it.
- Bias tee: the `biastee` setting (`--setting biastee=true`, `setting set`)
  or the rtl_tcp `0e` command.
- RX only, with no hardware time (see [Soapy capabilities](#soapy-capabilities)):
  no timed streams or commands, chained bursts or device barrier; timing
  falls back to the host.
- The host's DVB-T driver (`dvb_usb_rtl28xxu`) claims the dongle.
  librtlsdr detaches it when the server runs as root (the image's default),
  but blacklisting it on the host is recommended
  (`echo blacklist dvb_usb_rtl28xxu > /etc/modprobe.d/rtl-sdr.conf`).
- `--device /dev/bus/usb` snapshots the device nodes at container start. For
  a radio that may be plugged in later or re-enumerate (a remote radio that
  is powered down and comes back), bind the bus and allow USB character
  devices instead: `-v /dev/bus/usb:/dev/bus/usb --device-cgroup-rule
  'c 189:* rmw'`, with `sdrstreamctl rx --retry forever` on the client.

### UHD backend

The UHD backend calls `multi_usrp`, its streamers and its property tree
through a one-to-one adapter (`UsrpOps`), so its behaviour is tested
against a fake radio. It reports every capability but `registers`; `gpio`
and `sensors` where the motherboard lists any.

- `driver_args` are UHD device arguments (`type=b200,serial=...`); a
  `backend=` key is dropped. Host formats are `CF32`, `CS16` and `CS8`
  (`fc32`, `sc16`, `sc8`), with `sc16` on the wire.
- Channel fields map to the `set_rx_*` / `set_tx_*` calls: frequency through
  a tune request, overall gain or named gain elements, and, for RX only,
  `agc`, `dc_offset_auto` and `iq_balance_auto`. `freq_correction_ppm`
  other than 0 is `UNSUPPORTED`. `settings` keys are property tree paths,
  written as a `PROPERTY` `SET` would; any other key is `INVALID_ARGUMENT`.
  `has_agc` is not reported: UHD has no query for it.
- Device-timed commands run between `set_command_time` and
  `clear_command_time`; `next_pps` is the last PPS time plus one second.
  `Tune` reports UHD's `actual_rf` and `actual_dsp` and the centre they
  give.
- `StreamCommand` modes are `stream_cmd_t` modes, issued to every channel
  of the streamer. UHD refuses an untimed start on a streamer of more than
  one channel, as it cannot align them; there an untimed start is issued
  100 ms ahead on the device clock, and an untimed chained burst at the
  device time the previous one ends. `FINISH` is `STOP_CONTINUOUS`, which a
  radio that chains stream commands (B2xx, N2xx) takes after the burst in
  progress. An RFNoC radio ends each burst at its count and stops at once
  on `STOP_CONTINUOUS`, so there `FINISH` issues nothing.
- `SetChannels` releases the old streamer before making the new one, since
  UHD sets up the radio for every live streamer when one is made. On B2xx
  making a streamer resynchronizes the device time, reported as
  `device_time_rewritten`.
- `GetTime` and a `DEVICE` barrier read `get_time_now`, a register read
  through the control path behind every earlier command; `what: PPS` reads
  the time of the last PPS. `SetTime` sets the time now, or at the next PPS
  with `at_next_pps` or `what: PPS`.
- Reads map the metadata's `OVERFLOW`, `LATE_COMMAND`, `BROKEN_CHAIN` and
  `TIMEOUT` errors to those `rx_error` kinds, and any other to `other`.
- Transmit sends set `tx_metadata_t` `start_of_burst`, `end_of_burst` and
  `time_spec`; an untimed burst start on more than one channel is timed
  100 ms ahead, as for receive. `recv_async_msg` events map to transmit
  reports: `BURST_ACK` an acknowledgement, `UNDERFLOW` and
  `UNDERFLOW_IN_PACKET` an underflow, `TIME_ERROR` a late burst,
  `SEQ_ERROR` and `SEQ_ERROR_IN_BURST` a sequence error, any other
  `other`.
- `PROPERTY`: `LIST` gives the children of a path, `EXISTS` whether it is
  in the tree; `GET` and `SET` handle `bool`, `int`, `double` and `string`
  properties, converting a `SET` value to the property's type (other
  property types are `INVALID_ARGUMENT`). `GPIO` names are `BANK/ATTR`
  (`FP0/DDR`); a `mask` of 0 sets every bit. `SENSOR` values are typed
  (`b`, `i`, `d` or `s`), from the motherboard or, with `channel`, that
  channel. `SETTING` and `REGISTER` are `UNSUPPORTED`.

## Vendor directory

The server image carries no vendor firmware. Mount a directory at `/vendor`:

| path | used as |
|---|---|
| `/vendor/uhd/images` | `UHD_IMAGES_DIR` |
| `/vendor/bladerf/` | `BLADERF_SEARCH_DIR`: bladeRF FPGA images (`*.rbf`) |
| `/vendor/soapy/` | appended to `SOAPY_SDR_PLUGIN_PATH` |

What was found is reported in `Status.vendor` and a `VendorStatus` notice.

## Control: gRPC

The API is [`proto/sdrstream/v1/sdrstream.proto`](../proto/sdrstream/v1/sdrstream.proto).
The server listens on TCP and on a Unix domain socket; a client on the same
host uses the socket, and `ipc://` data endpoints, to avoid TCP entirely.

The socket, and every `ipc://` data endpoint the server binds, is mode
`--unix-mode` (octal, default `0660`) and, with `--unix-group NAME|GID`,
owned by that group; a directory the server creates for the socket is
reachable by the same classes. Connecting needs write permission
on the socket, so a server running as root in a container admits other host
users with `--unix-mode 0666`, or with `--unix-group` naming a group they
belong to (by gid, when the container has no such group name).

A session that cannot be established or breaks (connection refused,
permission denied, server gone) resolves every outstanding request with a
`CANCELLED` reply whose message carries the gRPC status, e.g.
`session ended: UNAVAILABLE: ... Permission denied`.

`Session` is a bidirectional stream. The client sends `Request{id, at, tags,
cmd}`; the server sends `Event`s: a `Reply` for each request id, and
`Notice`s it was not asked for (burst errors and transmit burst
acknowledgements, stream state, rtl_tcp clients, timed commands run, sensor
changes, streamer reopened, statistics).

### Ordering

Commands addressed to one radio run strictly in the order received. A
`Reply` means the driver call has returned. Radios run independently of each
other.

`Barrier` gives stronger guarantees: later commands in its scope (`RADIO`,
`SESSION`, `ALL`) wait until every earlier command in scope has reached its
level:

| level | meaning |
|---|---|
| `ACCEPTED` | queued by the server |
| `ISSUED` | the driver call returned |
| `DEVICE` | confirmed by a blocking readback through the device's control path (UHD: time read); falls back to `ISSUED`, reported in the reply, where the backend has none |

`include_scheduled` also waits for earlier host-scheduled commands.
`mark_streams` puts an `sdrstream_marker` tag with the barrier's marker id
into every data stream of the radios in scope, so a client can drain a
stream to exactly that point.

### Resources

- **Radio**: `RadioOpen` / `RadioConfigure` / `RadioClose` / `RadioInfo`.
  Changing the driver, host format or channel set restarts only that radio's
  streamers. `rx_mode: AUTO` runs receive while any RX stream is started;
  `MANUAL` leaves it to `StreamCommand`.
- **Data stream**: `StreamCreate` / `StreamStart` / `StreamStop` /
  `StreamDelete`. Any number per radio and channel, on channels of the
  radio's streamer (by default all of them). In `AUTO` a stream on another
  channel reopens the streamer with it added; in `MANUAL` it is
  `FAILED_PRECONDITION`, as is a `SetChannels` dropping a channel a stream
  uses.
  Transmit streams are described under [Transmit](#transmit).
  Deleting a radio deletes its streams.
- **Lifetime**: `SESSION` resources are released when the session ends;
  `PERSISTENT` ones remain.

Replies carry what the driver actually did: `ConfigureReply` the channel
state and master clock, `TuneReply` the RF and DSP frequencies per channel,
`SetChannelsReply` the packet size and side effects, `TimeReply` and every
`Execution` the host time immediately before and after the driver call.

### Device streaming

`StreamCommand` drives the radio's streamer as UHD stream commands do:
`START_CONTINUOUS`, `NUM_SAMPS_AND_DONE`, `NUM_SAMPS_AND_MORE` (chained),
`FINISH` (end a chain at its last requested sample) and `STOP`. A command on a
multi-channel streamer applies to all its channels. `SetChannels` reopens the
streamer, releasing the old one first, and reports the driver's side effects
in its reply and a `StreamerReopened` notice.

### Timing

Any `Request` may carry `at = Timing{clock, abs_ns | rel_ns | next_pps}`.

- `DEVICE` on a radio with timed commands: the command is queued on the
  device and takes effect on the sample.
- Otherwise the host scheduler runs it at the time, and `Execution.mode`
  says `HOST_SCHEDULED`.
- `rel_ns` is relative to the clock read when the command's turn comes, on
  the server: no network round trip is included.

Pending timed commands are listed with `ListPending` and cancelled with
`Cancel`. On tagged streams, `rx_time`, `rx_freq` and `rx_rate` mark the
sample where a change took effect, along with the request's own `tags`.

### Sequences

`Sequence{steps, repeat | forever}` runs its steps back to back on the
server, so a plan of many short steps does not pay a network round trip per
step. Each step may carry timing and tags. The reply holds every step's
reply; repeated sequences report each pass as a `SequenceProgress` notice.

### Driver access

`DriverAccess{kind, op, name, address, mask, value, channel, restore}` reaches
the driver where the backend supports it:

| kind | Soapy | UHD |
|---|---|---|
| `SETTING` | `readSetting` / `writeSetting` | — |
| `PROPERTY` | — | property tree path |
| `REGISTER` | `readRegister` / `writeRegister` | — |
| `GPIO` | `readGPIO` / `writeGPIO` | `get_gpio_attr` / `set_gpio_attr`, name `BANK/ATTR` |
| `SENSOR` | `readSensor` | `get_mboard_sensor` / `get_rx_sensor` |

Ops are `GET`, `SET`, `EXISTS` and `LIST`. Anything a backend cannot do is
an `UNSUPPORTED` error; a missing name is `NOT_FOUND`. A `SET` with
`restore: SEQUENCE_END` or `SESSION_END` writes the previous value back when
the sequence or session ends, however it ends. rtl_tcp client commands are
applied through the same paths when the stream allows control.

## Data plane

| transport | direction | format |
|---|---|---|
| ZeroMQ PUB / PUSH | RX | GNU Radio `zeromq` sink framing; with `tags`, the pass_tags header and PMT-serialized tags before each message; optionally each message zstd-compressed |
| ZeroMQ SUB / PULL | TX | the same framing from a GNU Radio sink; honours `tx_time`, `tx_sob`, `tx_eob` |
| rtl_tcp | RX | `RTL0` header, CU8 samples, 5-byte client commands |

Wire formats: `CF32`, `CS16`, `CS8`, `CU8`. Multiple channels are either one
endpoint per channel with identical offsets and tags (`SEPARATE`) or one
endpoint with each item holding a sample of every channel (`INTERLEAVED`).

Tags on RX streams:

| key | value | where |
|---|---|---|
| `rx_time` | tuple (uint64 seconds, double fraction) | stream start, every burst start, after any gap |
| `rx_freq`, `rx_rate` | double | where they change |
| `rx_eob` | bool | the last sample of a burst |
| `rx_error` | dict `{kind, time}` | the first sample after the error, with the `rx_time` that follows it |
| `sdrstream_marker` | uint64 | where a `mark_streams` barrier was reached |
| `squelch_sob` | nil | with a squelch, the item after the one where it is fully open (with an extension, the first item it outputs open) |
| `squelch_eob` | nil | with a squelch, the first item it outputs closed |
| request `tags` | as given | where that command took effect |

A radio has one reader thread for its receive streamer. It counts items from
the radio's open and hands each driver read, with its tags, to every started
stream without blocking. Each stream has a bounded queue and a sender
thread; when the queue is full the read is dropped and counted
(`dropped_messages`), and the next message sent carries
`rx_error{kind: overflow}` and `rx_time`. Message offsets count the radio's
items from the stream's creation, so they skip what a stream did not send.
A stream that starts mid-stream gets `rx_time`, `rx_rate` and `rx_freq` on
its first sample. `rx_freq`, `rx_rate` and request tags of a device-timed
command go on the first sample at or after its time; those of other
commands, and markers, on the next sample read. `rx_rate` and `rx_freq`
are per channel: a `SEPARATE` endpoint carries its channel's, an
`INTERLEAVED` one its first channel's. Without driver timestamps,
`rx_time` is the host clock's estimate.

GNU Radio's ZeroMQ sources drop tags in messages without items; sdrstream
attaches tags to the next item, and sends a tags-only message only when the
stream is idle, which GNU Radio clients do not see. A stream is idle when
the radio's streamer is stopped, every burst it was asked for has ended, or
the stream itself is stopped; so `Barrier{mark_streams}` after `STOP`, and
an `rx_error{late}` with no burst following, still reach sdrstream clients.
Each tag is sent once.

`libsdrstream-client` decodes these and returns reads of
`{n, eob, timed, time, error}`, with `SEPARATE` channels realigned.
`StreamWriter` encodes them for transmit streams: `send(channels, n,
BurstMeta{sob, eob, time_ns, tags})` converts from the caller's format, puts
`tx_time` and `tx_sob` on the first sample and `tx_eob` on the last, and
blocks up to a timeout when the socket's high water mark is reached.

### Compression

`ZmqTransport.compression` (`{codec: ZSTD, level: N}`) compresses a receive
stream losslessly; without it messages are exactly as above, for GNU Radio.
Each message, as it would be sent uncompressed (pass_tags header and tags,
then items), becomes one zstd frame with its content size in the frame
header. Frames are independent: no dictionary or state carries between
messages, so a PUB late joiner, a dropped message or a reconnect costs
nothing more than the message itself. Level 0 is zstd's level 1; negative
levels trade ratio for speed. Each stream compresses in its sender thread,
never in the radio's reader thread, with a reusable context.

`StreamCreateReply.compression` is the compression applied, level
resolved; a server that does not know the field returns it unset and sends
uncompressed, so clients read with the reply's value. Compression on a
transmit stream is `UNSUPPORTED`; a level outside zstd's range, or a level
without a codec, `INVALID_ARGUMENT`. rtl_tcp is never compressed.
`StreamStats.bytes` counts item bytes; `wire_bytes` counts bytes sent on
the sockets, after compression. `StreamReaderConfig.compression` makes
`libsdrstream-client` decompress, rejecting frames that are malformed, lack
a content size or exceed 256 MiB; `StreamReader::wire_bytes()` and
`message_bytes()` count what it received before and after decompression.
How much a stream compresses depends on the signal: noise in the low bits
of wide formats compresses little, quiet or narrowband signals in `cs16`
or `cf32` much more.

### Squelch

`ZmqTransport.squelch` gates a receive stream as GNU Radio's
`analog.pwr_squelch_cc` does with `gate` off: samples are sent while the
squelch is open and replaced by the format's zero (`cu8`: 127) while it is
closed, so offsets and rates are unchanged and long closed stretches
compress to almost nothing. It is `sdrstream_dsp`'s `PowerSquelch`, using
VOLK. Without extensions (below) it matches GNU Radio sample for sample
and tag for tag:

| field | meaning |
|---|---|
| `threshold_db` | open when the filtered power reaches this: dBFS (`\|x\|^2`, full scale 1), or dB above the noise floor with `NOISE_FLOOR` |
| `alpha` | power filter `y = alpha \|x\|^2 + (1 - alpha) y`, in (0, 1]; 0 takes it from `tau` |
| `tau` | the filter's time constant, seconds: `alpha = 1 - exp(-1 / (tau rate))` |
| `ramp` | raised-cosine attack and decay, samples; 0 opens and closes abruptly |
| `hold` | seconds kept open after the power falls below the threshold, restarted whenever it reaches it again; 0 closes at once, as GNU Radio |
| `tags` | `squelch_sob` and `squelch_eob` tags |
| `trigger_channel` | the radio channel whose power opens it; unset, the largest power of the stream's channels at each sample |
| `reference` | `ABSOLUTE` (unspecified) or `NOISE_FLOOR`: the threshold is relative to the estimated noise floor |
| `noise_window` | `NOISE_FLOOR`: seconds of history the floor is estimated from; 0 is 0.5 |
| `pre` | seconds opened ahead of the item where the squelch opens; needs `ramp` 0 |
| `min_open` | seconds the squelch stays open at least, from the item where it opens |

`NOISE_FLOOR`, `pre` and `min_open` are the extensions. A positive `pre`
or `min_open` is at least one item.

Each stream's sender thread gates every channel of a chunk identically in
the wire format, before interleaving and compression; the radio's reader
thread is not involved. Tags are valued PMT_NIL (`Value.nil`), go to every
endpoint of the stream, and need `ZmqTransport.tags` to be sent. Without
extensions they are placed as GNU Radio places them: `squelch_sob` on the
item after the squelch becomes fully open (after the ramp; so the opening
item, and a ramp's items, precede it) and `squelch_eob` on the first item
output closed. Without a ramp, a squelch that closes on the item after it
opened puts both on that item. With an extension, `squelch_sob` goes on
the first item output open (the first of `pre`, or of a ramp with a
non-zero gain) and `squelch_eob` on the first item output closed, so every
item from a `squelch_sob` up to its `squelch_eob` is passed.

Noise floor. The power the squelch is triggered by (`|x|^2` per item, the
largest over the stream's channels or that of `trigger_channel`) is
averaged over blocks of about 50 us (at least 16 items). The floor is the
25th percentile of the block means of the last `noise_window`, divided by
that percentile's ratio to the mean for complex Gaussian noise
(Wilson-Hilferty), so for Gaussian noise it is the mean noise power. It
is recomputed every 1/64 of the window, so the cost per item is bounded
and nothing is allocated once running. Bursts in fewer than about three
blocks in four barely move it; a step in the noise level is
followed within about a window (a quarter of it for a fall, three
quarters for a rise). The threshold is the floor times
`10^(threshold_db / 10)`, and the floor of all-zero input is -200 dBFS,
so silence stays closed. Until the first window is full the squelch passes
everything (a `squelch_sob` on the first item, a `squelch_eob` where it
first closes), so nothing is lost while it learns.

`pre` needs to know whether the squelch opens up to `pre` items later, so
the sender thread holds the last `pre` items of the stream, with their
tags, until later items decide them; they are then gated and sent at their
own offsets, each once. When the stream is idle (its radio stopped, or the
bursts it was asked for ended) or stopped, the held items are gated with
what is known and sent; an item opened ahead cannot be one already sent,
so after an idle the first items may open later than `pre` ahead. Items
held for `items_per_message` are sent then too. `min_open` keeps the
squelch open for that many items from the item where it opened, as well as
any `hold` after the power falls.

`tau`, `hold`, `pre`, `min_open` and the noise block are converted to items
at the rate of the reference channel (the trigger channel, else the first):
at creation, and again wherever its rate changes (`rx_rate`), keeping the
filtered power and state. The noise window keeps its count of blocks, so
at another rate the history and floor carry over and a partial block
restarts; if the count changes (blocks at their 16 item minimum) the
history restarts, the floor in use being kept until it is full again.
`StreamCreateReply.squelch` is the squelch as applied: `alpha` resolved
at the rate when it was created, `reference` `ABSOLUTE` when unspecified,
and a `NOISE_FLOOR` `noise_window` of 0 as 0.5. Starting the stream (and
so restarting it after a stop) resets the squelch to muted with zero power
and, with `NOISE_FLOOR`, a new warm-up; if a `squelch_sob` was sent
without its `squelch_eob`, the first item after the start carries the
`squelch_eob`, so they always pair. Chunks dropped for a full queue leave
the state as it was, as GNU Radio would see samples lost before it.
`StreamStats.squelch_open_items` counts items passed with a non-zero gain
(ramps included), `squelch_opens` the times it began to open (with an
extension, the times the output opened), and `squelch_noise_floor_db` the
floor in dBFS once estimated.

A squelch on a transmit stream is `UNSUPPORTED`; a non-finite threshold,
`alpha` outside [0, 1], `alpha` 0 without a positive `tau`, a negative
`hold`, a `ramp` over 2^20, a `trigger_channel` that is not a stream
channel, an unknown `reference`, a `noise_window` outside [0, 10] s, a
`pre` outside [0, 1] s or with a `ramp`, or a negative or non-finite
`min_open` `INVALID_ARGUMENT`; `tau`, `NOISE_FLOOR`, `pre` or `min_open`
without a known rate `FAILED_PRECONDITION`. rtl_tcp streams have none.

For ADS-B (Mode S: an 8 us preamble of 0.5 us pulses at 0, 1, 3.5 and
4.5 us, then 56 or 112 us of pulse position data), `sdrstreamctl`'s
`--squelch-auto` (preset `adsb`) is `NOISE_FLOOR` at 7 dB, `tau` 1 us (about
a pulse), `pre` 10 us (the trigger's latency, the preamble and quiet ahead
of it), `hold` 8 us (longer than any gap between a frame's pulses) and
`min_open` 125 us (a 112 bit frame), so each frame passes whole. The
threshold is the lowest whose open fraction on noise alone is negligible:
`tools/squelch_sim.py` runs this estimator and gate over complex Gaussian
noise at 2.4 Msps (unquantized and as CU8 with 2 to 8 LSB of noise alike):

| threshold, dB above the floor | open, % of items | opens per second |
|---|---|---|
| 6 | 3.2 | 240 |
| 6.5 | 0.81 | 60 |
| 7 | 0.17 | 13 |
| 7.5 | 0.030 | 2.2 |
| 8 | 0.004 | 0.3 |
| 9 | 0 | 0 |

Through the 1 us filter a frame's power reaches about half that of its
pulses, so they need about 3 dB more than the threshold. `--squelch-auto
--squelch 9` trades a little sensitivity for no noise-only opens in the
simulation. The `dump1090`
test stage checks that recordings with and without `--squelch-auto`
decode the same messages, with the squelch open for under 1% of items
after the floor is learnt.

### Transmit

`StreamCreate{direction: TX}` takes samples on a ZeroMQ `PULL` (default) or
`SUB` socket, bound (default) or connected with `connect`, in GNU Radio sink
framing with `tags`, in `wire_format` (default the host format): one
endpoint per channel aligned by offset (`SEPARATE`) or one `INTERLEAVED`
endpoint. Channels default to the radio's open transmit streamer, else its
configured TX channels, else 0. Transmit does not depend on `rx_mode`.

A radio has one transmit writer thread and a bounded queue of chunks, fed by
a receiver thread per stream that decodes the stream and converts it to the
host format. A full queue blocks the receiver, so the sender sees the
socket's back-pressure. One transmit stream per radio may be started at a
time (`FAILED_PRECONDITION` otherwise); starting it reopens the streamer on
its channels if they differ. Tags are honoured as gr-uhd's `usrp_sink`
does:

| tag | effect |
|---|---|
| `tx_sob` | starts a burst |
| `tx_time` | tuple (uint64 seconds, double fraction): the burst starts at that device time |
| `tx_eob` | ends the burst at that sample (`END_BURST` / `end_of_burst`) |
| none | samples stream continuously, untimed |

A read is split into chunks at `tx_sob` and `tx_time` and after `tx_eob`.
The writer writes each chunk to the device, its flags on the right
samples, until it is all taken. A late chunk (reported at write time) is
dropped. Stopping or deleting a stream drops what it has queued and ends a
burst it left open. A separate thread reads the device's transmit reports
(`readStreamStatus` / `recv_async_msg`) and publishes them for the stream
that last wrote: a `BurstAck` notice for an acknowledged end of burst, and
a `BurstError` (`UNDERFLOW`, `LATE`, `SEQUENCE`, `OTHER`) for errors.
`StreamStats` counts `items` written, `underflows`, `late` bursts, `bursts`
acknowledged and `dropped_messages` (chunks dropped, malformed messages).
After repeated hard write errors the radio is taken as lost, as for
receive. Retuning on a `tx_freq` tag is not supported: tune with `Tune` at a
device time instead.

### rtl_tcp

An rtl_tcp stream serves one RX channel as CU8 to any number of rtl_tcp
clients on `listen` (empty: `0.0.0.0:1234`; port 0 picks one). Each client
gets the 12-byte header `RTL0`, tuner type, gain count: the tuner type is
`tuner_type` if set, else the rtlsdr driver's tuner (`E4000` 1, `FC0012` 2,
`FC0013` 3, `FC2580` 4, `R820T` 5, `R828D` 6), else R820T; the gain count is
that of the 29-entry R820T gain table. Each client has a 2 MiB send buffer;
samples that do not fit are dropped for that client and counted.

With `allow_control`, client commands are applied through the same paths as
session commands, on the radio's ordered queue; otherwise they are read and
ignored. Each one is reported in an `RtlTcpClient` notice, applied or
ignored with the reason.

| code | command | applied as |
|---|---|---|
| `01` | frequency | `Tune` |
| `02` | sample rate | `RadioConfigure` rate |
| `03` | gain mode | `agc` (0 automatic) |
| `04` | gain, tenths of a dB | `gain`, clamped to the range |
| `05` | frequency correction | `freq_correction_ppm` |
| `06` | IF gain (stage << 16 \| tenths) | gain element `IF<stage>`, else `IF` |
| `08` | RTL AGC | setting `digital_agc` |
| `09` | direct sampling | setting `direct_samp` |
| `0a` | offset tuning | setting `offset_tune` |
| `0d` | gain by index | the R820T table entry as `gain` |
| `0e` | bias tee | setting `biastee` |
| `07`, `0b`, `0c` | test mode, crystal frequencies | ignored |

Settings are applied only if the driver lists them (`getSettingInfo`), on
the device or the channel.

## sdrstreamctl

The radio is described by a YAML config with the fields of `RadioOpen`,
parsed strictly into the protobuf message: unknown fields and wrong types are
errors. Command line flags override fields.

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

`-s/--server` (or `SDRSTREAM_SERVER`) is `host:port` or `unix:/path`, before
or after the command. Radios and streams made by `radio open` and `stream
create` are `PERSISTENT`; `rx` and `tx` open theirs with `SESSION` lifetime,
so they are released however the command ends.

| command | does |
|---|---|
| `rx` | open, stream and record: SigMF, raw file or stdout |
| `tx` | open and transmit from SigMF, raw file or stdin |
| `devices [--backend soapy\|uhd] [--filter ARGS]` | enumerate |
| `radio open\|configure [-c FILE] [overrides]` | open or change a radio |
| `radio close\|info -r ID` | |
| `tune -r ID FREQ [--channel N] [--at WHEN]` | |
| `time get\|set -r ID` | device time; `set now --pps` at the next PPS |
| `stream create ID -r RADIO [--format] [--channels] [--layout] [--socket] [--endpoint] [--tags] [--compress] [--squelch ...] \| [--rtltcp HOST:PORT --allow-control]` | |
| `stream start\|stop\|delete ID` | |
| `seq run FILE` | a YAML `Sequence`; prints its reply and progress |
| `pending list`, `pending cancel ID` | timed commands and sequences |
| `setting\|property\|register\|gpio\|sensor get\|set\|list\|exists -r ID` | driver access |
| `status`, `events`, `call FILE` | state, notices, raw Requests |

Overrides: `-r/--radio`, `--backend soapy|uhd`, `--driver-args`,
`--host-format`, `--freq`,
`--rate`, `--gain`, `--bandwidth`, `--antenna`, `--setting key=value`, and
`--channel` (`--channels` for `rx`) choosing the channels they apply to.
Numbers take SI suffixes (`1090M`, `2.4M`, `100k`, `5u`). `--at` is `+SECONDS`
(relative, device clock), `SECONDS` since the epoch (host clock) or `pps`;
`--clock host|device` overrides.

`rx` flags: `--format cf32|cs16|cs8|cu8`, `-o BASE|-` (`--raw` for a raw
file), `--duration SECONDS` or `--nsamples N`, `--start-at +SECONDS|EPOCH`,
`--data ENDPOINT`, `--socket push|pub`, `--tags/--no-tags`,
`--compress none|zstd[:LEVEL]` (default none), the squelch flags below,
`--description`, `--author`, `-q`, `--stall-timeout SECONDS` (default 10),
`--retry N|forever` (default 0), `--retry-delay SECONDS` (default 1),
`--retry-max-delay SECONDS` (default 30). It opens the radio, creates a tagged
ZeroMQ PUSH stream and reads it with `libsdrstream-client`. With
`--start-at` the radio opens with `rx_mode: MANUAL` and a `StreamCommand`
(`NUM_SAMPS_AND_DONE` for a known length) starts it, device timed where the
radio has timed streams, else host scheduled. The data endpoint is
`ipc://` beside the server's socket for a `unix:` server, else
`tcp://*:0` reached at the server's host; `--data tcp://HOST:PORT` binds
`tcp://*:PORT` on the server and connects to `HOST:PORT`. `--compress`
asks for a compressed stream and reads it with the compression the server
applied. A progress line on stderr shows samples, rate, errors, drops,
the data rate on the wire (Mbps), the compression ratio when compressing,
the fraction of samples the squelch passed (from its tags) when squelching,
its noise floor with `NOISE_FLOOR`, elapsed and remaining time; the rates count from the first sample
received, and read `waiting` before it (e.g. until a timed start). When
the reader of `-o -` exits, or on Ctrl-C, `rx` finishes the recording and
exits 0.

Squelch flags, for `rx` and `stream create`: `--squelch DB` enables it with
that threshold (write negative values `--squelch=-40`, or after `--squelch`
as their own argument), `--squelch-alpha A` (default 1e-4, GNU Radio's) or
`--squelch-tau SECONDS`, `--squelch-ramp SAMPLES`, `--squelch-hold
SECONDS`, `--squelch-tags/--no-squelch-tags` (default on),
`--squelch-channel N`, `--squelch-reference absolute|noise` (with `noise`,
`--squelch` is dB above the noise floor), `--squelch-pre SECONDS`,
`--squelch-min-open SECONDS` and `--squelch-noise-window SECONDS`.
`--squelch-auto [PRESET]` enables the preset `adsb` (the only one, and the
default): `--squelch-reference noise --squelch 7 --squelch-tau 1u
--squelch-pre 10u --squelch-hold 8u --squelch-min-open 125u`
([Squelch](#squelch)); the other squelch flags given override it, so with it
`--squelch DB` is dB above the floor. The others without `--squelch` or
`--squelch-auto` are an error. With a `NOISE_FLOOR` squelch, `rx`'s
progress line shows the floor (`floor -42.1 dBFS`) from the stream stats
the server sends every `--status-interval` (default 5 s; not with 0).

An attempt fails when the server cannot be reached or the session ends,
the radio cannot be opened or its stream made or started, the server
reports the radio lost, or no samples arrive for `--stall-timeout` while
streaming. Without `--retry` that ends `rx` with status 1. With it, `rx`
logs the failure (`rx: attempt N failed: ...; retrying in D s`), even with
`-q`, waits, and starts a new attempt: a new session, the radio reopened,
the stream recreated, keeping the output open. The delay starts at
`--retry-delay` and doubles up to `--retry-max-delay`; an attempt that
streamed for `--retry-max-delay` resets it and the count of `--retry N`
failures in a row. Errors the server reports as `INVALID_ARGUMENT` or
`UNSUPPORTED`, and command line and config errors, are not retried. A timed
start applies until samples have been written; later attempts start at
once. `--nsamples` and `--duration` count samples written across attempts.
SigMF output gets a `reconnect` annotation, its comment the error, and a
new capture segment where samples resume; raw output simply continues. The
progress line counts reconnects and shows `waiting` until samples flow.

`tx` flags: `-i BASE|FILE|-` (a SigMF recording; `--raw` for a raw file,
`-` for raw samples on stdin), `--format cf32|cs16|cs8|cu8` (raw input,
default cf32), `--channels`, `--repeat N|forever` (default 1),
`--start-at +SECONDS|EPOCH`, `--burst`, `--gap SECONDS` (between bursts,
default 0), `--retune-captures`, `--data ENDPOINT` (as for `rx`),
`--timeout SECONDS` (default 10), `--strict`, `-q`, and the radio overrides
(`--backend`, `--freq`, `--rate`, `--gain`, ...). The input's datatype is the
stream's wire format; the SigMF sample rate and first capture's
`core:frequency` configure the TX channels unless overridden, and the
recording's `core:num_channels` must match the channels (raw input takes
their count). `tx` opens the radio (`SESSION`), creates a tagged `PULL`
stream (`INTERLEAVED` for more than one channel) and sends with
`StreamWriter`:

- untimed, the input streams continuously, `tx_sob` on its first sample and
  `tx_eob` on the last sample of the last repetition;
- `--start-at` times the first sample: on the device clock where the radio
  has timed streams (`+S` from the device time read after setup, `EPOCH`
  converted with the host-device offset), else by waiting on the host and
  sending untimed;
- `--burst` sends each repetition as its own burst, repetition `k` timed at
  start + `k` (length / rate + gap), the start 0.5 s ahead if not given;
- `--retune-captures` issues a device-timed `Tune` of the TX channels for
  each capture segment with `core:frequency`, at the time of its first
  sample in each repetition, before sending that segment's samples; it needs
  timed streams and a file.

Stdin is read as it arrives, one sample held back until more come or the
input ends, so the last sample carries `tx_eob`; stdin cannot repeat. A
progress line on stderr shows samples, rate, underflows, late bursts and
the repetition. After the last sample, `tx` waits for the device to
acknowledge every burst (or report it late), for at most the samples' time
plus `--timeout`. Ctrl-C stops at once: the stream is deleted with its
session, ending the burst, and `tx` exits 0. It exits 1 on a failure, and
with `--strict` also if the device reported an underflow, a late burst or
another transmit error.

The server takes a radio as lost after repeated hard read errors (the
device unplugged or powered off): it sends `RadioLost`, deletes the radio's
streams and closes it, so clients see the failure at once rather than a
stall.

SigMF: `rx` writes `BASE.sigmf-data` and `BASE.sigmf-meta`:

| field | from |
|---|---|
| `core:datatype` | the wire format (`cf32_le`, `ci16_le`, `ci8`, `cu8`) |
| `core:sample_rate` | the channel's rate in the `RadioOpen` reply |
| `core:num_channels` | channels, interleaved, if more than one |
| `core:hw`, `core:recorder` | driver and hardware key; `sdrstream` |
| `core:description`, `core:author` | flags |
| capture `core:frequency` | the reply, then `rx_freq` tags |
| capture `core:datetime` | `rx_time` converted to UTC with the host-device offset read by `GetTime` at open |
| annotations | `rx_error` (label the kind) and samples missing from the stream (label `dropped`) |

A capture segment starts at the first sample, at an `rx_time` that does
not follow on from the previous segment, and at an `rx_freq` change. The
reader validates strictly: unknown `core:` fields, unsupported datatypes,
captures out of order or past the data are errors; other namespaces are
ignored. `tx` reads the datatype, sample rate and frequency from the
metadata unless the config overrides them, and can retune at each capture
segment's frequency.

## Examples

### dump1090 reading a remote RTL-SDR

dump1090 (FlightAware's) reads samples from stdin (`--ifile - --iformat
UC8`, 2.4 Msps), so `sdrstreamctl rx` on the decoding host pipes them in.

On the host with the radio (the USB bus is bound so a radio that comes back
after a power cut is seen again; see [RTL-SDR](#rtl-sdr)):

```bash
docker run -d --name sdrstream \
    -v /dev/bus/usb:/dev/bus/usb --device-cgroup-rule 'c 189:* rmw' \
    -p 50051:50051 -p 5600:5600 sdrstream
```

On the decoding host, with the config above as `adsb.yaml`:

```bash
docker run --rm -i -v "$PWD/adsb.yaml:/adsb.yaml:ro" sdrstreamctl \
    rx -s radio-host:50051 -c /adsb.yaml --format cu8 --data tcp://radio-host:5600 \
    --retry forever -o - -q \
  | dump1090 --ifile - --iformat UC8 --lat "$LAT" --lon "$LON" --write-json /dev/shm
```

`rx` opens the radio with session lifetime, has the server bind a ZeroMQ
PUSH stream at CU8 on `tcp://*:5600`, connects to it and writes the samples
to stdout. When dump1090 exits, the pipe closes, `rx` exits 0, the session
ends and the radio and stream are released. Gain is adjusted from another
shell with `sdrstreamctl radio configure -r adsb --gain 40`.

With `--retry forever` the radio host may come and go (power, network, the
radio unplugged): `rx` keeps stdout open, logs each failure, and every
`--retry-delay` (doubling to `--retry-max-delay`) reconnects, reopens the
radio and resumes writing samples. dump1090 sees only a pause in its input,
so it needs no wrapper of its own.

On the radio's own host, with `/run/sdrstream` shared with the server
container, control uses the Unix socket and samples an `ipc://` endpoint:

```bash
sdrstreamctl rx -s unix:/run/sdrstream/sdrstream.sock -c adsb.yaml --format cu8 -o - -q \
  | dump1090 --ifile - --iformat UC8 --write-json /dev/shm
```

To send only the frames (zero between them, which compresses to almost
nothing), add `--compress zstd --squelch-auto` ([Squelch](#squelch)).

The `dump1090` test stage runs both against `soapy_sim` with
`signal=adsb`, which transmits DF17 identification and airborne position
squitters, and checks the aircraft in `aircraft.json`; it also restarts the
server under `rx --retry forever | dump1090` and checks decoding resumes.

### Recording to SigMF

```bash
sdrstreamctl rx -s radio-host:50051 -c b210.yaml --format cs16 \
    --duration 10 --start-at +2 -o capture
```

`rx` opens the radio in `MANUAL` receive mode, creates a tagged stream and
starts a `NUM_SAMPS_AND_DONE` burst of ten seconds of samples two seconds
ahead on the device clock where the radio has one. It writes
`capture.sigmf-data` (`ci16_le`) and `capture.sigmf-meta`: a capture segment
at the start and at each discontinuous `rx_time` or changed `rx_freq`,
annotations for any overflow or dropped samples.

### Transmitting from SigMF

```bash
sdrstreamctl tx -s radio-host:50051 -c b210.yaml -i capture --gain 0 \
    --repeat 3 --burst --gap 0.5 --start-at +1 --retune-captures --strict
```

`tx` reads the datatype, rate and frequency from `capture.sigmf-meta`
(flags and the config override them), opens the radio's TX channel for the
command's lifetime, creates a tagged ZeroMQ PULL stream and sends three
bursts: the first one second ahead on the device clock, each with `tx_sob`
and `tx_time` on its first sample and `tx_eob` on its last, 0.5 s apart.
Each capture segment's `core:frequency` becomes a device-timed `Tune` at
that segment's first sample. It waits for the radio to acknowledge the
bursts and exits 1 if any underflowed or was late. Without `--burst` the
repetitions stream back to back as one burst; `-i - --format cs16` reads
raw samples from stdin.

### A synchronized two-channel start with a self-test skew check

Some two-channel radios can pair their channels one sample apart each time
the two-channel streamer is opened, and expose a receive self-test (a known
sequence injected into both channels at once) as a property. A client checks
and corrects the pairing like this, all through the session:

1. `RadioOpen{backend: UHD, rx_mode: MANUAL, ...}`;
   `DriverAccess{PROPERTY, EXISTS, name: <self-test path>}` tells it whether
   the check can run. Without the property the skew is unknown and nothing
   else changes; radios without the fault skip the check.
2. `SetChannels{channels: [0, 1]}` reopens the streamer.
3. One `Sequence`, run on the server:
   - `DriverAccess{PROPERTY, SET, true, restore: SEQUENCE_END}`
   - `GetTime` (t_a)
   - `StreamCommand{NUM_SAMPS_AND_DONE, n}` at `{DEVICE, rel_ns: D}`
   - `Barrier{RADIO, DEVICE}` (t_b)
   - `GetTime` at `{DEVICE, rel_ns: D + n / rate + margin}`, which holds
     the sequence until the burst has been captured

   The barrier's readback goes through the same control path as the stream
   command, so `t_b < t_a + D` confirms the start reached both channels
   before its time. The self-test is switched back off when the sequence
   ends, after the burst, and also if the session drops.
4. The client reads the burst from the `INTERLEAVED` stream, correlates the
   two channels to find the lag, and delays the early channel by that many
   samples from then on.
5. Each later two-channel burst is the same sequence without the property
   steps. If a read reports `rx_error{kind: late}`, the client issues
   `StreamCommand{STOP}` with `Barrier{mark_streams: true}`, drains to the
   marker, and retries with a larger `D`.

### An application on the same host

An application links `libsdrstream-client`, connects to
`unix:///run/sdrstream/sdrstream.sock`, and asks for `ipc://` endpoints, so
control and samples stay off TCP.

## Container images

One multi-stage `Dockerfile` on Alpine, built for `linux/amd64` and
`linux/arm64`:

| stage | contents |
|---|---|
| `deps` | toolchain, gRPC, protobuf, ZeroMQ, SoapySDR, UHD, bladeRF, librtlsdr |
| `soapy-modules` | SoapyRTLSDR, SoapyUHD, SoapyBladeRF built from pinned tags |
| `build` | sdrstream and its tests; `/out/{server,ctl,sim}` |
| `check`, `coverage` | unit and end to end tests; line coverage gate |
| `sdrstream` | server runtime |
| `sdrstreamctl` | client runtime |
| `grcompat` | GNU Radio ZeroMQ and gr-osmosdr rtl_tcp compatibility tests |
| `dump1090` | dump1090 decoding `sdrstreamctl rx` from the simulated radio |
| `hwcheck` | `sdrstreamctl`, `sdrstream-zmqtool` and the hardware tests |

## Testing

- Unit tests (GoogleTest): framing and PMT encoding, zstd message
  compression (round trips, independent frames, malformed frames), the
  power squelch against GNU Radio fixtures in every format, its noise floor
  estimate (Gaussian noise levels, sparse bursts, steps, warm-up), `pre`
  across call splits and `min_open`, the `adsb` preset on noise, rtl_tcp,
  format conversion, scheduler, sequences, config parsing, SigMF, channel
  realignment.
- End to end against `soapy_sim`: sessions over TCP and the Unix socket,
  `rx`/`tx` with SigMF round trips, timed and chained bursts, ordering and
  barriers, driver access and restore, session cleanup, the synchronized
  two-channel start, compressed and uncompressed streams of one radio
  carrying the same samples and tags, squelched streams gating a plain
  stream's samples per channel, across rate changes and restarts, and
  with `pre` keeping offsets and tags and sending held items when idle or
  stopped. Transmit streams: the sim's capture holds exactly the
  samples sent, timed bursts start at their device time, late bursts and
  underflows are reported, one and two channels, wire format conversion,
  SUB and connect, stop and delete. `tx`: SigMF of every datatype, repeats,
  bursts, timed and late starts, retuning per capture, raw files and stdin,
  two channels, Ctrl-C and errors.
- `soapy_sim` device args: `serial`, `rx_channels`, `tx_channels`,
  `signal=adsb`; `driver_key`, `hardware_key`, `manufacturer`, `product`,
  `freq_range=MIN:MAX` (reported) and `tune_range=MIN:MAX` (clamped to) to
  present as another driver, e.g. SoapyRTLSDR with a Blog V4; and `presence=PATH`: the device exists only while `PATH`
  does; while it is missing, enumeration and opening fail and reads fail
  (`vanish=error`, the default) or time out (`vanish=timeout`). The `rx`
  retry tests use it for a radio that disappears and returns, and restart
  the server under a running `rx`. Transmit settings: `tx_capture_path`
  (samples written, per channel), `tx_buffer` (samples a write may run
  ahead of the device time), and read-only `tx_bursts` and `tx_freq_log`
  (each burst's start and length; where the transmitted frequency
  changed), also written to `tx_capture_path.log` when the stream closes.
- The UHD backend against a fake `UsrpOps`: a two-channel radio with a
  device clock, command time, timed and chained stream commands, packet
  metadata and errors, and a property tree, including the synchronized
  two-channel start through a property; its transmit streamer paces sends,
  starts bursts at their time, reports late bursts, underflows and burst
  acknowledgements.
- Compatibility: GNU Radio's ZeroMQ source decoding sdrstream streams with
  tags, sdrstream decoding a GNU Radio ZeroMQ sink, a GNU Radio flowgraph's
  tagged bursts (`tx_sob`, `tx_time`, `tx_eob`) through a `push_sink` to a
  transmit stream, squelched streams matching GNU Radio's
  `pwr_squelch_cc` on a plain stream sample for sample and tag for tag,
  gr-osmosdr's rtl_tcp source, dump1090 reading from `sdrstreamctl rx`,
  plain or squelched and compressed, and decoding the same messages from
  recordings with and without `--squelch-auto`.
- Coverage above 85% (gcovr); clang-format LLVM.
- CPU: `tests/sdrstream_rx_bench` (built with the tests) feeds a receive
  stream pre-generated chunks of the simulated ADS-B signal (default CS8
  from the radio, as SoapyRTLSDR delivers, and CU8 on the wire, at
  2.4 Msps) as fast as it sends them, and reports the sender's CPU per
  item and as a fraction of a core at that rate; `--zstd`,
  `--squelch-auto`, `--host-format`, `--wire-format`, `--chunk` and
  `--items-per-message` select the stream. `tools/profile-stream.sh BUILD
  SECONDS [RX_ARGS...]`, in the build container, runs `sdrstreamd` with the
  simulated ADS-B radio under `sdrstreamctl rx` and reports the server's
  CPU per thread, with `PERF=1` also a `perf` profile (the container needs
  `--cap-add PERFMON`). Not run in CI.
- Hardware: `tools/hw-check.sh` runs `tests/hardware` against an attached
  radio, per backend: enumeration, SigMF capture with no errors or drops
  and non-zero signal, device-timed start, chained timed bursts
  (`NUM_SAMPS_AND_MORE` then `NUM_SAMPS_AND_DONE`) arriving as one
  contiguous burst at the requested time followed by a queued untimed
  burst, a device barrier returning before a timed start, UHD property
  access, rtl_tcp header, rate and retune, and `rx | dump1090` without
  drops. Transmit, at 433.92 MHz and 0 dB gain in bursts of 40 ms: a
  device-timed burst acknowledged without underflow, a burst timed at the
  stream's start reported late, and a stream starved between two pieces
  reporting an underflow. Checks needing a capability the device lacks (by
  `radio info`) are skipped. On an RTL-SDR Blog V4 (`tools/hw-check.sh
  --args driver=rtlsdr`) it also checks the reported range, the rtl_tcp
  tuner type 6 and 29 gains, 2.4 Msps without drops at 1090 MHz and
  7.1 MHz, and the `biastee` setting reading back. Not run in CI. The tests
  take `SDRSTREAM_HW_ARGS` (device args; unset skips them),
  `SDRSTREAM_HW_BACKENDS` (default `uhd,soapy`, or `soapy` when the device
  args name a `driver=`),
  `SDRSTREAM_HW_SOAPY_ARGS` (default `driver=uhd,` and the device args),
  `SDRSTREAM_HW_FREQ`, `SDRSTREAM_HW_GAIN`, `SDRSTREAM_HW_RATE`,
  `SDRSTREAM_HW_HOST` (the server's address for data) and
  `SDRSTREAM_SERVER`. A timed burst's first `rx_time` may trail the
  requested time by the radio's receive DSP latency; the check allows 64
  samples and 5 us.
