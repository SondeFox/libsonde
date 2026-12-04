# Architecture: how samples become events

This page follows a block of samples through libsonde, from a push call to
the event callback, and names the file each stage lives in. It is for readers
who want to know where a behaviour comes from before they open the source.
Signatures are in the [API reference](../reference/api.md).

```mermaid
flowchart TD
    host["Host: SDR driver, file reader or packet radio"]
    api["C API: range checks, src/c_api.cpp"]
    queue["Bounded queue and worker thread, src/context.cpp"]
    fan["Fan-out to the decode chains, src/context.cpp"]
    host -->|"IQ, FM audio or radio symbols"| api
    api -->|"use_worker_thread = 1"| queue --> fan
    api -->|"use_worker_thread = 0"| fan
    subgraph chain["One decode chain per target frequency, src/pipeline.cpp"]
        chan["Channelizer: target to DC, filter, decimate"]
        notch["IQ DC notch"]
        disc["FM discriminator, audio DC removal"]
        tone["Amateur lanes: Horus Binary, RTTY"]
        mf["Channel IQ lanes: DFM matched filter"]
        audio["Audio lanes: RS41, DFM, M10/M20, AFSK"]
        frames["Frame decoders: line code, FEC, checksums"]
        chan --> notch --> disc --> audio --> frames
        chan --> tone
        notch --> mf --> frames
    end
    store["Target store, src/target_store.cpp"]
    cb["Event callback: TELEMETRY, TARGET_RENAMED"]
    fan -->|"IQ: every chain"| chan
    fan -->|"FM audio: first chain"| audio
    fan -->|"radio symbols: first chain"| frames
    tone --> store
    frames --> store --> cb
```

## Entry (`src/c_api.cpp`)

The host pushes complex IQ (`sonde_push_iq`, `sonde_push_iq_retained`),
FM-demodulated audio (`sonde_push_fm_audio`), or the hard symbols of one
frame from a packet radio (`sonde_push_radio_symbols`). This layer checks
the numbers that come with them and refuses a call before anything is
processed ([hostile-input.md](hostile-input.md)). The IQ sample format is
that of the context, fixed when it is created.

## Queue and worker (`src/context.{h,cpp}`)

With `use_worker_thread` set, a push copies its block, puts a job on a
bounded queue and returns; one worker thread runs the jobs in order.
Without it, the push runs the same code before it returns. The queue's
limit is explained in [threading-and-memory.md](threading-and-memory.md).

## Decode chains (`src/context.cpp`, `src/pipeline.{h,cpp}`)

A chain is one `Pipeline`: a channelizer, a discriminator and a set of
decoder lanes, tuned to one frequency. A context starts with one chain on
`center_frequency_hz`. `sonde_set_scan_targets` replaces the set with up to
`SONDE_MAX_SCAN_CHAINS` (6) chains, and every IQ block is offered to each.
FM audio and radio symbols carry one channel and go to the first chain only.

A chain reaches its target by digital translation inside the pushed
passband, so a target farther than half the sample rate from the pushed
centre cannot be decoded from that block. Once scan targets have been set,
such a chain skips the block; before that, the single chain decodes the
passband centre instead. A change of the listen frequency of 1 Hz or more
is a new signal: the channel state and the decoders' cross-frame state
(RS41 calibration, the DFM serial accumulator) are cleared, so that nothing
learned from one sonde is stamped onto another. A band scan plan sweeps the
first chain through such retunes; a frame with a valid checksum holds the
sweep, which resumes after 12 seconds of signal time without one.

## Channelizer (`src/channelizer.{h,cpp}`)

The channelizer mixes the listen frequency to DC, low-pass filters the
result and decimates it to a channel sampled at about 96 kHz. It comes
first because a discriminator fed the whole passband follows the strongest
carrier in it, not the one at DC, and takes in the noise of the whole
passband. Input already at or below the channel rate passes through with
only the frequency shift. The filter structure and the channel rate differ
between the [numeric profiles](numeric-profiles.md).

## DC notch and FM discriminator (`src/pipeline.cpp`)

A narrow notch removes a DC offset inside the channel (the centre spike of a
receiver tuned to the target), which the channel filter cannot remove. The
discriminator takes the phase step between successive samples, and a slow
tracker removes the constant offset an off-tune signal leaves in it. If a
sample that is not a number, or an infinity, has reached these trackers,
the chain restarts them and the channel filter and hands the lanes silence.

## Decoder lanes (`src/multi_demod.{h,cpp}` and the decoder files)

| Lane | Fed with | Files in `src/` |
|---|---|---|
| RS41 | discriminator audio | `rs41_demod`, `rs41_decoder`, `rs41_protocol`, `rs41_calibration`, `reed_solomon` |
| DFM | discriminator audio, and the notched channel IQ through per-tone matched filters | `multi_demod`, `dfm_decoder`, `dfm_lane_embedded` (embedded profile) |
| M10 / M20 | discriminator audio | `multi_demod`, `m10_decoder` |
| iMet-1 / iMet-4, SRS-C50 | reference profile: the notched channel IQ; embedded profile, and FM audio input: discriminator audio | `afsk_lanes`, `afsk_demod`, `imet_decoder`, `c50_decoder` |
| Horus Binary, openSTRATOkit RTTY | the channel IQ before the notch (one of their tones may sit on DC) | `amateur_lanes`, `amateur_demod`, `horus_decoder`, `amateur_packets.h` |

A DFM frame found by both of its front ends is decoded and emitted once.
The amateur lanes need channel IQ, so `sonde_push_fm_audio` does not feed
them. Radio symbols skip every demodulator and go to the RS41 or DFM frame
decoder. The configuration and `sonde_set_decoders` decide which lanes run.

## Target store (`src/target_store.{h,cpp}`)

Each telemetry record updates a map keyed by serial, which
`sonde_get_active_targets` copies out. A record with a type and a frequency
but no serial is stored under a provisional key, `<TYPE>-<kHz>kHz`; when the
serial arrives, that entry is replaced and the rename is reported. The
provisional key exists only in the store: the telemetry event for such a
frame carries an empty serial. Nothing removes an entry by age:
`TargetStore::ageOut` exists and has no caller.

## Events

The store is updated first, then the callback is called. Of the seven
`sonde_event_type` values, the sources emit two:

| Event | Sent | Where |
|---|---|---|
| `SONDE_EVENT_TELEMETRY` | yes, one per record a lane emits | `src/context.cpp`, `makeChain` |
| `SONDE_EVENT_TARGET_RENAMED` | yes, once per adoption, before the telemetry that caused it | same |
| `SONDE_EVENT_SIGNAL` | no | the signal callback in `src/pipeline.h` is never invoked |
| `SONDE_EVENT_FRAME` | no | no code constructs it |
| `SONDE_EVENT_STATS` | no | `Context::emitStats` is declared and not defined |
| `SONDE_EVENT_LOST_TARGET` | no | nothing ages targets out |
| `SONDE_EVENT_PREDICTION` | no | no code fills a `sonde_chase_state` |

It follows that `chase` is NULL and the
statistics fields of `sonde_event` are zero on every event sent; a test
program that replayed two recordings from `testdata/` saw that, and only
these two event types. With `sonde_set_failed_frame_capture` on, M10 / M20
frames that failed their checksum also arrive as `SONDE_EVENT_TELEMETRY`,
with `crc_ok` 0 and type unknown. The fields of a record are in
[telemetry.md](../reference/telemetry.md).

## What the library does not do

- No hardware: the host tunes, captures and pushes samples.
- No networking: nothing is uploaded or fetched. The Horus payload list is
  handed in as text by the host (`sonde_set_horus_payload_ids`).
- No file formats: the sources under `src/` open no file. `cli/main.cpp`
  reads WAV, raw IQ and unsigned 8-bit IQ files for `sonde_replay`.
- No landing prediction, although `sonde.h` declares a structure for it.

From the operating system it takes memory, one thread per worker-backed
context and the wall clock (iMet and amateur frames carry no date).
