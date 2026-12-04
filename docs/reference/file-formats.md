# Data file formats

Reference for the data files under `testdata/` (recordings, fixtures, golden
vector files) and for the input files `sonde_replay` accepts. It is for
readers who replay the recordings, feed their own captures to the tool, or
read the fixtures from other code. Where the files come from:
[`testdata/README.md`](../../testdata/README.md) and
[`PROVENANCE.md`](../../PROVENANCE.md). The recordings carry what the sondes
transmitted, so the commands below print serials, times and positions.

## Recordings (`testdata/*.bin`)

Raw files without a header: little-endian `int16` samples. The tests and
`sonde_replay` read them with `fread` into `int16_t` and do not swap bytes.

| File | Content | Sample format | Rate | Size | Duration |
|---|---|---|---|---|---|
| `rs41_real_fm96k_i16.bin` | RS41, FM-discriminator audio | mono; value = radians per sample x 10000 | 96 kHz | 328320 bytes, 164160 samples | 1.71 s |
| `dfm_real_fm96k_i16.bin` | DFM, FM-discriminator audio | as above | 96 kHz | 108000 bytes, 54000 samples | 0.56 s |
| `dfm_real_iq250k_i16.bin` | DFM, IQ | interleaved IQ pairs, in-phase first | 250 kS/s | 2750000 bytes, 687500 complex samples | 2.75 s |
| `dfm_real_serial_iq50k_i16.bin` | DFM, IQ | interleaved IQ pairs, in-phase first | 50 kS/s | 6003100 bytes, 1500775 complex samples | 30 s |

The scale of the audio files is the one the tests undo (`raw / 10000.0f`) and
the default of `--audio-scale`. For `int16` IQ the reference profile
multiplies each value by 1/32768 (`src/context.cpp`); the embedded profile
takes the integers as they are.

Read the audio files with `--fm-audio --int16`, the IQ files with `--int16`:

<!-- verify: run; expect 13 lines /^\[telemetry\]/ -->
```sh
build/cli/sonde_replay --input testdata/rs41_real_fm96k_i16.bin --fm-audio --int16 --sample-rate 96000
build/cli/sonde_replay --input testdata/dfm_real_fm96k_i16.bin --fm-audio --int16 --sample-rate 96000
build/cli/sonde_replay --input testdata/dfm_real_iq250k_i16.bin --int16 --sample-rate 250000
```

These print 2, 2 and 9 `[telemetry]` lines. The 30 s recording is the only one
long enough for the DFM serial to assemble:

<!-- verify: run -->
```sh
build/cli/sonde_replay --input testdata/dfm_real_serial_iq50k_i16.bin --int16 --sample-rate 50000
```

Run for this page with the reference profile it printed 102 `[telemetry]`
lines; with `--dump-frames`, 30 of the 102 `FRAME` lines had `pec=1` and 23
had `conf=1` ([telemetry.md](telemetry.md)). The test that replays this file
accepts 97 to 107 records, with a narrower channel filter than the tool's.

The IQ commands give no `--center` and no `--freq`: the tool then decodes at
the centre of the passband, and the sonde is within 1.2 kHz of it in both
files (comments in `tests/test_other_sondes.cpp`). `frequency_hz` in the
output is the tool's default centre, 403500000, not that of the recording.

## RS41 calibration fixtures (`testdata/rs41_humidity/`)

`cal_blob_<serial>.bin` (two files) is the calibration data of one RS41 as
transmitted: 816 bytes, the 51 calibration subframes of 16 bytes each in
subframe order (0x00 to 0x32), so subframe `n` starts at byte `16 * n`.
Coefficients are 4-byte little-endian IEEE-754 floats at fixed byte offsets
(`src/rs41_calibration.h`). The 8 characters at offset 0x00D are the serial
that is also in the file name.

`flight_vectors.csv` has a header line and eight rows of 17 comma-separated
columns, without quoting:

| Column | Content |
|---|---|
| `serial` | which of the two blobs the row belongs to |
| `regime` | `warm`, `moist`, `cold` or `dry`; each serial has one row of each |
| `frame` | an integer; the test reads it and does not use it |
| `altitude_m` | altitude given to the humidity conversion, m |
| `expected_rh_pct` | the humidity this library's conversion gives, percent; the test allows a difference of 0.02 |
| `m0` .. `m11` | the twelve raw measurement values of the frame's PTU packet, in the order `CalibrationStore::rawMeasurements` returns them (`m0`, `m1`, `m2`: temperature sensor and its two references) |

The reader is `tests/test_rs41_calibration.cpp`. The expected values are the
conversion's own output, not an outside measurement
([`testdata/README.md`](../../testdata/README.md)).

## Golden vector files (`testdata/golden/`)

Both files are text: one record per line, fields separated by tabs, lines
that begin with `#` are comments, and the first field is the record type.
They hold the parameters of synthetic signals and what the Kotlin decoders of
the SondeFox apps made of them; the tests rebuild the signals and compare.
They cannot be regenerated from this repository. The tests read them from
`testdata/golden` of the source tree (`SONDE_TESTDATA_DIR` does not move them).

### `afsk/afsk_equivalence.tsv` (reader: `tests/afsk_signal.h`)

| Type | Fields after the type | Meaning |
|---|---|---|
| `S` | name, kind (`imet` or `c50`), rate, baud_mBd, mark_mHz, space_mHz, deviation_Hz, offset_Hz, amp_milli, sigma_micro, seed, frequency_Hz, clock_ms, lead_idle, gap_idle, tail_idle | starts a scenario: the signal to synthesise, the listen frequency and the wall clock |
| `B` | hex | one burst of bytes, sent as 8N1 UART |
| `T` | type, serial, confirmed, timestamp_ms, lat, lon, alt, speed, heading, climb, temperature, humidity, pressure, battery, sats, frame_counter, hdop, type_code | one telemetry record of the Kotlin decoders |
| `C` | imet: ok, CRC failures; c50: ok, ok inverted, failures | packet counters |
| `X` | none | ends the scenario |

In a `T` line lat, lon and alt are the IEEE-754 bits of the `double` in hex,
temperature to battery those of the `float`; `nan` stands for any NaN; speed,
heading, climb and hdop are integers `floor(v * 1e6 + 0.5)`; `-` marks an
absent serial, hdop or type code. The file has 7 scenarios (4 `imet`,
3 `c50`) with 42 `B` and 42 `T` lines.

### `amateur/amateur_equivalence.tsv` (reader: `tests/amateur_signal.h`)

Text fields write `%`, `~`, control characters, DEL and non-ASCII bytes as
`%XX`; `~` alone is the empty string. Numbers marked f64 or f32 are the
IEEE-754 bit pattern in hex without padding, `nan` when absent.

| Type | Fields after the type | Meaning |
|---|---|---|
| `I` | text | the payload-ID list the Kotlin decoders used |
| `G` | text, result | a payload-ID list and its parse: `id=callsign;...` or `-` |
| `E` | rawhex, wirehex | Horus link-layer encoding of a packet |
| `L` | rawbytes, wirehex, then rawhex and corrected, or `-` | Horus link-layer decoding |
| `P` | hex, corrected, then the 24 packet fields or `-` | Horus packet decoding |
| `U` | text, then the 14 sentence fields or `-` | openSTRATOkit sentence parsing |
| `S` | name, kind (`horus` or `rtty`), rate, baud_milli, tones_milli_hz (comma list), amp_milli, sigma_micro, seed, frequency_hz, clock_ms, lead, gap, tail | starts a scenario |
| `B` | payload | `horus`: the raw packet in hex; `rtty`: the sentence as text |
| `T` | type, serial, subtype, timestamp_ms, lat, lon, alt, speed, heading, climb (f64), temp, humidity, pressure, battery (f32), sats, frame, crc, serial_confirmed, epoch_complete, raw_frame_hex, payload_id, payload_callsign, baud_rate, time_of_day | one record the Kotlin lane published |
| `C` | ok, rejected, acquisitions | counters |
| `X` | none | ends the scenario |

Packet fields of `P`: version, payload_id, callsign, frame, hour, minute,
second, time_of_day, lat, lon, alt, speed, sats, temperature, battery, climb,
pressure, humidity, via, upload_allowed, internal_c, custom_len, corrected,
rawhex. Sentence fields of `U`: callsign, packet, hour, minute, second, lat,
lon, alt, battery, temperature, humidity, sats, has_custom, sentence (text).
The file has 1 `I`, 20 `G`, 72 `E`, 72 `L`, 3513 `P` and 468 `U` lines and
7 scenarios (4 `horus`, 3 `rtty`) with 38 `B` and 36 `T` lines:

<!-- verify: run -->
```sh
grep -v '^#' testdata/golden/amateur/amateur_equivalence.tsv | cut -f1 | sort | uniq -c
```

## Input files of `sonde_replay`

Raw input has no header and is read in the byte order of the host
(`cli/main.cpp`); bytes after the last whole sample are ignored.

| Options | File content | Bytes per sample | Conversion |
|---|---|---|---|
| `--input F` | interleaved `float32` IQ pairs, in-phase first | 8 | none; full scale is 1 |
| `--input F --int16` | interleaved `int16` IQ pairs | 4 | reference profile: multiplied by 1/32768 |
| `--cu8 F` | interleaved unsigned 8-bit IQ pairs | 2 | (x - 127.4) / 128 |
| `--input F --fm-audio` | mono `float32` FM audio, radians per sample | 4 | none |
| `--input F --fm-audio --int16` | mono `int16` FM audio | 2 | divided by `--audio-scale` (default 10000) |
| `--input F --fm-audio`, `F` a WAV | see below | | 16-bit PCM divided by 32768 |

The rate is `--sample-rate` (alias `--rate`, default 48000) and must lie
within 1000 to 100000000 Hz. `--cu8` excludes `--fm-audio` and `--int16`.

An input is read as WAV only with `--fm-audio`, when its name ends in
`.wav` (in any case) or its first twelve bytes are a RIFF/WAVE header, from
a file, a pipe or a redirect alike. Without `--fm-audio`, or with `--cu8`,
an input with such a header is refused with exit status 2, and so is an RF64,
BW64 or RIFX file, with or without `--fm-audio`. Accepted:

- RIFF with chunks in any order; the first `fmt ` and the first `data` chunk
  count;
- 16-bit PCM or 32-bit float samples, plain or `WAVE_FORMAT_EXTENSIBLE`;
- 1 to 64 channels, averaged to mono;
- a `data` size beyond the end of the file (all ones, as a streaming writer
  leaves it), or of 0 in an unfinished file: the samples then run to the end
  of the file.

The rate is the file's; `--sample-rate` and `--audio-scale` are not used. The
whole file is read into memory and pushed in one call. Any other WAV, and
one whose own rate is outside 1000 to 100000000 Hz, cannot be read: exit
status 1.

<!-- verify: skip (needs files the reader must supply) -->
```sh
build/cli/sonde_replay --input capture.cf32 --sample-rate 250000 --center 403000000
build/cli/sonde_replay --cu8 capture.cu8 --rate 250000 --center 403000000
build/cli/sonde_replay --input audio.f32 --fm-audio --sample-rate 96000
build/cli/sonde_replay --input audio.wav --fm-audio
```

The other options are in [sonde_replay.md](sonde_replay.md); what the output
lines mean is in [telemetry.md](telemetry.md).
