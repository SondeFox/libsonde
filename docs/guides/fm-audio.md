# Decode FM audio and WAV files

How to decode from the audio output of an FM receiver instead of IQ: with
`sonde_replay`, and from your own program. Use this when all you have is a
narrow-band FM receiver or a recording made with one.

## What works on FM audio and what does not

FM audio is the output of a frequency discriminator: one real number per
sample. RS41, DFM and M10 / M20 are decoded from it, and iMet-1 / iMet-4
and SRS-C50 when the AFSK lanes are on (`SONDE_DECODERS_AFSK`,
`sonde_replay --afsk`). The amateur lanes
(Horus Binary and RTTY) are not: they need channel IQ, and
`sonde_push_fm_audio` does not feed them.

| | |
|---|---|
| Unit | radians per sample, as a quadrature discriminator gives it |
| Sample rate | 1000 Hz to 100 MHz; it is named in every push, there is no configured audio rate |
| Out-of-range values | need not be finite or in any range: a sample that is not a number counts as silence, and the reference profile clips beyond ±32768 ([values a caller hands over](../explanation/hostile-input.md)) |

The receiver's audio path must be wide and flat enough for the sonde's
symbols; a voice filter or de-emphasis destroys them. The two recordings in
`testdata/` were made at 96 kHz.

## With `sonde_replay`

Raw 16-bit audio, scaled so that 10000 counts are one radian per sample
(the scale of the two `*_fm96k_i16.bin` recordings; `--audio-scale` sets
another):

<!-- verify: run; expect 2 lines /^\[telemetry\]/ -->
```sh
build/cli/sonde_replay --input testdata/rs41_real_fm96k_i16.bin --fm-audio --int16 --sample-rate 96000
```

A WAV file carries its own sample rate, so none is given. The block below
wraps the same recording in a WAV header first (Python's standard library)
and decodes that:

<!-- verify: run; expect 2 lines /^\[telemetry\]/ -->
```sh
python3 - <<'PY'
import wave
with open("testdata/rs41_real_fm96k_i16.bin", "rb") as f:
    pcm = f.read()
with wave.open("build/rs41.wav", "wb") as w:
    w.setnchannels(1)
    w.setsampwidth(2)
    w.setframerate(96000)
    w.writeframes(pcm)
PY
build/cli/sonde_replay --input build/rs41.wav --fm-audio
```

`sonde_replay` reads 16-bit PCM and 32-bit float WAV files.
[Its reference page](../reference/sonde_replay.md) has the details, and
[file formats](../reference/file-formats.md) the exact subset.

## From your own program

[`examples/decode_fm_audio.c`](../../examples/decode_fm_audio.c) is the whole
program. The part that differs from the IQ case is the push:

<!-- include: examples/decode_fm_audio.c -->
```c
    while ((n = fread(pcm, sizeof pcm[0], 8192, f)) > 0) {
        for (size_t i = 0; i < n; i++) audio[i] = (float)pcm[i] / scale;
        /* There is no configured audio rate: every push names it. */
        if (sonde_push_fm_audio(ctx, audio, n, rate) != 0) {
            fprintf(stderr, "sample rate %s is outside what libsonde takes\n", argv[2]);
            break;
        }
    }
```

<!-- verify: run; expect 2 lines /^RS41 serial confirmed/ -->
```sh
build/examples/example_decode_fm_audio testdata/rs41_real_fm96k_i16.bin 96000 10000
```

The frequency in the telemetry is whatever `sonde_set_frequency` or the
configuration last named: audio carries no frequency of its own. Set it to
the frequency the receiver is tuned to, and set it again on every retune;
the decoders take a change of frequency as a change of signal and start
their per-sonde state afresh.

## A sound card as the source

Any program that writes raw mono samples to a pipe can feed
`sonde_replay --fm-audio --input /dev/stdin`. Two things to know.

The scale is not radians: a sound card's 16-bit samples are counts.
`sonde.h` says the reference profile decodes audio handed over at another
scale as long as its peaks stay below 32768. The RS41 recording of this
repository, whose samples peak below that, decodes with its counts passed
through unscaled:

<!-- verify: run; expect 2 lines /^\[telemetry\]/ -->
```sh
build/cli/sonde_replay --input testdata/rs41_real_fm96k_i16.bin --fm-audio --int16 --sample-rate 96000 --audio-scale 1
```

Nothing was measured with a sound card, so no setting for one is given
here.

A pipe gives the same records as a file, for raw samples and for a WAV
alike ([`sonde_replay` reference](../reference/sonde_replay.md#pipes)). A
WAV is read whole before decoding starts, so a stream that never ends has to
be raw samples.
