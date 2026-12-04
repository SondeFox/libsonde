# `sonde_replay`: options and exit status

Reference for the command-line tool in `cli/`. It pushes a file (or a pipe)
through the library and prints what is decoded. It is built with the
library when libsonde is the top-level project (`SONDE_BUILD_CLI`), as
`build/cli/sonde_replay`; a reference-profile build with the tests on also
builds `sonde_replay_embedded`, the same tool on the embedded profile.

## Synopsis

```text
sonde_replay --input FILE --sample-rate HZ [--center HZ] [--fm-audio] [--int16]
sonde_replay --cu8 FILE --rate HZ --center HZ [--freq HZ] [--push N] [--dump-frames]
```

## Options

| Option | Meaning | Default |
|---|---|---|
| `--input FILE` | the input: interleaved 32-bit float IQ, unless another option says otherwise. `/dev/stdin` reads a pipe | required, unless `--cu8` |
| `--cu8 FILE` | the input, as unsigned 8-bit interleaved IQ, converted as `(x - 127.4) / 128` | |
| `--sample-rate HZ`, `--rate HZ` | input sample rate, 1000 to 100000000. A WAV file's own rate is used instead | 48000 |
| `--center HZ` | the frequency the IQ is centred on, 0 to 1e12 | 403500000 |
| `--freq HZ` | the frequency to decode | the centre |
| `--int16` | IQ is interleaved 16-bit signed; with `--fm-audio`, mono 16-bit audio divided by `--audio-scale` | |
| `--fm-audio` | the input is mono FM-discriminator audio: raw 32-bit float, raw 16-bit with `--int16`, or a WAV file (16-bit PCM or 32-bit float) | |
| `--audio-scale N` | 16-bit counts per radian per sample, 1e-30 to 1e30 | 10000 |
| `--push N` | complex samples per push, 1 to 67108864. On a marginal IQ signal the number of frames decoded can differ by some frames between one value and another | 16384 |
| `--dump-frames` | print one `FRAME` line per telemetry record instead of the readable lines | |
| `--rs41-only` | RS41 decoder only | RS41, DFM and M10 / M20 |
| `--afsk` | also run the AFSK lanes (iMet-1 / iMet-4, SRS-C50) | off |
| `--amateur` | also run the amateur lanes (Horus Binary, openSTRATOkit RTTY) | off |
| `--bandwidth HZ` | total width of the channel filter | 48000 |
| `--demod-rate HZ` | demodulator rate for the embedded profile: 0, or 8000 to 1000000 (48000 and 96000 are the supported choices) | 0 |
| `-h`, `--help` | print the options | |

The tool decodes on the calling thread, one context, one frequency.

## Output

On standard output.

Without `--dump-frames`: a `replaying ...` line, then per record a
`[telemetry]` line (and a `[raw]` line when the frame carried raw
measurement channels), then `done: pushed N samples`.

With `--dump-frames`: nothing but one `FRAME` line per record, with every
field at full precision and the frame in hex (a `RENAMED` line for a rename
event), and a closing `END pushed=N frames=M`.

[Telemetry fields](telemetry.md) describes both line formats.
`--dump-frames` output is deterministic: two builds of one numeric profile
decode a file identically exactly when their dumps are equal. The two
profiles are not expected to give the same dump.

## Exit status

| Status | When |
|---|---|
| 0 | the input was replayed, whether or not anything was decoded |
| 1 | the input could not be opened or read, held no samples, or is a WAV file the tool cannot read |
| 2 | an option is unknown, lacks its value, or has a value that is not a number or is outside its range; no input is named; `--cu8` is combined with `--fm-audio` or `--int16`; the input is a WAV file and `--fm-audio` was not given, or `--cu8` was; the input is an RF64, BW64 or RIFX file |

The block below asserts those statuses; the repository's checks run it.
The second `test` line names no sample rate, so 48000 is assumed for a
recording made at 250000: nothing is decoded, and the status is still 0.
`--input testdata` names a directory, which cannot be read. The `printf`
line writes a file that starts the way a BW64 file does.

<!-- verify: run -->
```sh
status() { rc=0; "$@" > /dev/null 2>&1 || rc=$?; echo $rc; }
replay=build/cli/sonde_replay
rec=testdata/dfm_real_iq250k_i16.bin
test "$(status $replay --input $rec --int16 --sample-rate 250000)" = 0
test "$(status $replay --input $rec --int16)" = 0
test "$(status $replay --input /nonexistent)" = 1
test "$(status $replay --input /dev/null --sample-rate 250000)" = 1
test "$(status $replay --no-such-option)" = 2
test "$(status $replay --input $rec --int16 --sample-rate 5)" = 2
test "$(status $replay --input $rec --int16 --sample-rate fast)" = 2
test "$(status $replay --input)" = 2
test "$(status $replay --input $rec --int16 --sample-rate 250000 --center 1e13)" = 2
test "$(status $replay --input $rec --int16 --sample-rate 250000 --demod-rate 5)" = 2
test "$(status $replay --input $rec --int16 --sample-rate 250000 --push 0)" = 2
test "$(status $replay --input testdata --sample-rate 250000)" = 1
test "$(status $replay --input $rec --int16 --sample-rate 250000 --fm-audio --audio-scale 0)" = 2
test "$(status $replay --sample-rate 250000)" = 2
test "$(status $replay --cu8 $rec --int16)" = 2
printf 'BW64----WAVEds64' > build/bw64.bin
test "$(status $replay --input build/bw64.bin --sample-rate 250000)" = 2
```

An RF64, BW64 or RIFX file is recognised by its first twelve bytes and
refused under any name, from a file or a pipe, with or without
`--fm-audio`: replayed as raw samples it would decode nothing and report
success.

## Pipes

A pipe is read once, front to back: `--input /dev/stdin` (or a FIFO, or a
redirect) gives the same records as the same bytes in a file. That holds
for raw samples and for a WAV file alike; a WAV is recognised by its first
twelve bytes on any of them, and is read whole before decoding starts.

<!-- verify: run; expect 2 lines /^\[telemetry\]/ -->
```sh
cat testdata/rs41_real_fm96k_i16.bin | build/cli/sonde_replay --input /dev/stdin --fm-audio --int16 --sample-rate 96000
```

## This page against the tool

Every option the tool's own `--help` prints is in the table above:

<!-- verify: run -->
```sh
for option in $(build/cli/sonde_replay --help 2>&1 | grep -o -- '--[a-z0-9-]*' | sort -u); do
    grep -q -- "\`$option" docs/reference/sonde_replay.md || { echo "not documented: $option"; exit 1; }
done
```
