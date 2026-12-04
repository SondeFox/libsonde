# Feed live IQ from an SDR

How to get samples from a radio into the decoder as they arrive: first with
`sonde_replay` on a pipe, then from your own program. libsonde itself opens
no device; something else has to produce the samples.

## What the samples must be

| | |
|---|---|
| Format | interleaved I, Q: 32-bit float (within ±1), or 16-bit signed. `sonde_replay` also converts unsigned 8-bit, as `(x - 127.4) / 128` |
| Sample rate | 1000 Hz to 100 MHz (`SONDE_MIN_SAMPLE_RATE_HZ`, `SONDE_MAX_SAMPLE_RATE_HZ`); a rate inside that range at which no enabled decoder has a few samples per symbol is accepted and decodes nothing |
| Tuning | the sonde within half the sample rate of the centre the radio is tuned to; you tell the library both frequencies |

What this repository's recordings and tests show to work:

| Input | Decoded | Shown by |
|---|---|---|
| 16-bit IQ at 250 kS/s, sonde 1.19 kHz from the tuned centre | DFM, 9 frames in 2.75 s, both when the sonde's frequency is named and when only the centre is | `testdata/dfm_real_iq250k_i16.bin` |
| 16-bit IQ at 50 kS/s | DFM, serial confirmed within the 30 s | `testdata/dfm_real_serial_iq50k_i16.bin` |
| unsigned 8-bit IQ at 250 kS/s, peaks at ±100 of 127 | DFM, the same 9 frames | the block further down, which converts the first recording |
| FM audio at 96 kHz | RS41 and DFM | the two `*_fm96k_i16.bin` recordings |

No sensitivity figure, no lowest usable rate per sonde type and no tuning
tolerance beyond these cases is given: they have not been measured here.
The level matters less than the absence of clipping:
`sonde_count_clipped_floats` counts samples at the rails before you push
them.

Many receivers have a spur at their own centre frequency. Tune the radio a
few hundred kilohertz to the side of the sonde and let the library shift:
pass the radio's frequency as the centre and the sonde's as the frequency to
decode.

## `sonde_replay` on a pipe

`sonde_replay` reads IQ from a pipe when the input is `/dev/stdin`. With a
recording in place of a radio:

<!-- verify: run; expect 9 lines /^\[telemetry\]/ -->
```sh
cat testdata/dfm_real_iq250k_i16.bin | build/cli/sonde_replay --input /dev/stdin --int16 --sample-rate 250000
```

With an RTL-SDR dongle, `rtl_sdr` writes unsigned 8-bit IQ to its standard
output, which is the format `--cu8` reads. This tunes the radio to
403.0 MHz and decodes a sonde on 403.3 MHz:

<!-- verify: skip (needs an RTL-SDR dongle and a sonde in range) -->
```sh
rtl_sdr -f 403000000 -s 960000 - | build/cli/sonde_replay --cu8 /dev/stdin --rate 960000 --center 403000000 --freq 403300000
```

That pipeline has not been run by this repository's checks: they have no
radio. What they run is the same `--cu8 /dev/stdin` path with a recording
converted to unsigned 8 bits:

<!-- verify: run; expect 9 lines /^\[telemetry\]/ -->
```sh
python3 - <<'PY'
import array
iq = array.array("h")
with open("testdata/dfm_real_iq250k_i16.bin", "rb") as f:
    iq.frombytes(f.read())
peak = max(abs(x) for x in iq)
with open("build/dfm.cu8", "wb") as f:
    f.write(bytes(int(round(x / peak * 100 + 127.4)) for x in iq))
PY
cat build/dfm.cu8 | build/cli/sonde_replay --cu8 /dev/stdin --rate 250000 --center 405800000 --freq 405801190
```

Telemetry appears as frames are decoded; `sonde_replay` ends when its input
ends.

FM audio (`--fm-audio`) works through a pipe in the same way, as raw
samples: see [FM audio](fm-audio.md).

## From your own program

The shape is the same as in the tutorial, with three differences.

**Keep the worker thread.** `sonde_config_defaults` turns it on:
`sonde_push_iq` then copies the block into a queue and returns, and the
decoding happens on the library's thread. Your radio callback is not held
up, and your event callback runs on the library's thread, not yours
([threading](../explanation/threading-and-memory.md)).

**Say where the buffer is centred.** Pass the radio's centre frequency with
every push and select the sonde with `sonde_set_frequency`:

```c
/* once, and again whenever the user picks another sonde */
sonde_set_frequency(ctx, 403.3e6);

/* in the radio's sample callback: n complex float samples at 960 kS/s,
 * the radio tuned to 403.0 MHz */
if (sonde_push_iq(ctx, samples, n, 960000.0, 403.0e6) != 0) {
    /* refused: a rate or frequency outside its range, or out of memory */
}
```

**Push the blocks as the device delivers them.** How a stream is cut into
blocks matters a little to the result: on a marginal signal the number of
frames decoded can differ by some frames between one block size and
another, and a bad sample costs the rest of its block. Very large blocks,
seconds of signal in one push, change the result more, most of all in the
embedded profile: keep blocks short. The replay tool pushes 16384 samples
at a time unless `--push` says otherwise.

**Watch for overload.** When decoding cannot keep up, the queue drops
blocks rather than grow. `sonde_get_queue_overruns` counts them; a number
that keeps rising means the processor is too slow for this sample rate, and
it looks exactly like "no signal" otherwise.

If your radio library hands you a buffer you can keep until the decoder is
done with it, `sonde_push_iq_retained` avoids the copy; its release callback
has rules of its own ([API reference](../reference/api.md#push-samples)).

## What a bad sample costs

A sample that is not a number costs the signal from there to the end of the
pushed block and a moment after it; the decoder then carries on. Push in
small blocks if your source can produce such samples. Rates and frequencies
outside their ranges are refused with -1. [Values a caller hands over](../explanation/hostile-input.md)
has the whole contract.
