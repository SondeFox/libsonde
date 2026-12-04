# Hostile input: what the C API checks

This page explains the contract for the values a caller hands to libsonde,
as `sonde.h` states it at API version 0.4 (`SONDE_API_VERSION_MINOR` 4):
what is refused, what is taken and at what cost, what the caller still has
to guarantee, and how this is tested. It is for readers who feed the library
from a source they do not control. Signatures are in the
[API reference](../reference/api.md).

## Two kinds of value, two rules

A sample rate, a frequency, a scan plan or an enum field is one number per
call. It is checked at the C boundary (`src/c_api.cpp`) before anything is
processed, and a call with a value outside its range returns -1
(`sonde_context_create`: NULL) and changes nothing. The reason is in the
header: what a decoder derives from a rate is an integer conversion, and
such a conversion has no defined result for a number that is not one or
does not fit.

A sample value is one of millions per second. Samples are not refused; a
push with any sample values returns 0. The contract says instead what a bad
sample costs.

## Numbers that are refused

| Macro | Value | Bounds |
|---|---|---|
| `SONDE_MIN_SAMPLE_RATE_HZ`, `SONDE_MAX_SAMPLE_RATE_HZ` | 1000.0, 100000000.0 | a sample rate, bounds included |
| `SONDE_MAX_FREQUENCY_HZ` | 1.0e12 | a frequency to decode: 0 up to this value |
| `SONDE_MAX_SCAN_STEPS` | 1000000.0 | `(stop_hz - start_hz) / step_hz` of a band plan |
| `SONDE_MAX_SCAN_DWELL_MS` | 3600000.0 | `dwell_ms` of a band plan |
| `SONDE_MIN_DEMOD_RATE_HZ`, `SONDE_MAX_DEMOD_RATE_HZ` | 8000.0, 1000000.0 | a demodulator rate other than 0 |
| `SONDE_MAX_SCAN_CHAINS` | 6 | the number of scan targets |

| Value | Taken when | Otherwise |
|---|---|---|
| `sonde_config.sample_format` | one of the two `sonde_sample_format` values | no context (NULL) |
| `sonde_config.input_sample_rate` | within the sample-rate range | NULL |
| `sonde_config.center_frequency_hz` | 0 up to `SONDE_MAX_FREQUENCY_HZ` | NULL |
| Rate of an IQ push | exactly 0, meaning the configured rate, or within the range | -1 |
| Rate of `sonde_push_fm_audio` | within the range; 0 is refused, there is no configured audio rate | -1 |
| Centre of an IQ push | at most `SONDE_MAX_FREQUENCY_HZ` in magnitude; a value not above 0 means "none given" | -1 |
| Context, buffer, `count` of a push | not NULL, not 0 | -1 |
| `sonde_set_frequency` | 0 up to `SONDE_MAX_FREQUENCY_HZ` | -1 |
| `sonde_set_scan_targets` | at most 6 frequencies, each in that range | -1, the set stays |
| `sonde_set_scan_plan`, `mode` | one of the two `sonde_scan_mode` values | -1 |
| Band plan | `start_hz`, `stop_hz` in the frequency range and `stop_hz > start_hz`; `step_hz` above 0 and at most `SONDE_MAX_FREQUENCY_HZ`; step count and dwell within their maxima, dwell above 0 | -1, the installed plan stays |
| Manual plan | its four numbers are not used and not checked | |
| `sonde_set_demod_rate` | 0, or within the demodulator range | -1 |
| `sonde_set_channel_bandwidth` | any number; it is clamped to 4 kHz .. 96 kHz | -1 for a value that is not a number |
| `sonde_push_radio_symbols` | `struct_size` at least this layout, `data` not NULL, an RS41 or DFM type, enough bits for one frame | -1 |
| `sonde_set_horus_payload_ids` | a list that is well-formed as a whole and within its size limits | -1, the previous table stays |

A value that is not a number fails every range. An enum field is read as
the integer stored in it, because a C caller can store any integer there.
For a retained push a refusal still runs `release` once
([threading-and-memory.md](threading-and-memory.md)).

Taken does not mean useful. A rate inside the range is accepted even when
no enabled decoder can work at it, and such samples are ignored; a
frequency far from the pushed passband is accepted and cannot be reached.

For this page a C program linked against the library, in both numeric
profiles, called `sonde_context_create`, the three push functions,
`sonde_set_frequency`, `sonde_set_scan_plan`, `sonde_set_scan_targets`,
`sonde_set_demod_rate`, `sonde_set_channel_bandwidth` and
`sonde_push_radio_symbols` with values on both sides of these rules, and
counted the `release` calls of refused retained pushes. Every result
agreed with `sonde.h`.

## Sample values

| Input | Sample | What happens |
|---|---|---|
| Float IQ, reference profile | within full scale, \|I\|, \|Q\| <= 1 | the intended range |
| | not a number, or an infinity | costs the signal from that sample to the end of the pushed block, plus the moment the channel filter takes to fill again (it is restarted, as after a retune). The loss grows with the size of the push. A sample among the last of its block costs the following block instead. Decoding resumes with the block after the lost one |
| | finite, far beyond full scale | taken as it is; disturbs the receiver's DC estimates, which can cost seconds of signal. One so large that a product of two samples exceeds a float (beyond about 1e19 times full scale) is treated like an infinity |
| Float IQ, embedded profile | beyond full scale | outside the contract: the integer front end is sized for \|I\|, \|Q\| <= 1 and wraps beyond it; it does not clip |
| | not a number | taken as some value far beyond full scale |
| int16 IQ | any | every value is valid: full scale is the type's range |
| FM audio, both profiles | not a number | counts as silence |
| FM audio, reference profile | outside -32768 <= x < 32768, an infinity included | clipped to the bound on its side. So audio handed over at another scale (sample counts in place of radians) decodes as long as its peaks stay below 32768, and with its peaks clipped beyond that |
| FM audio, embedded profile | the same | clipped or counted as silence, as each decoder does it |

So nothing is refused, FM audio is the one input that is clipped, and a bad
sample costs signal time and not the context: decoding resumes. Because the
receiver notices a bad IQ sample at the end of the pushed block, a host that
cannot rule such samples out pushes in small blocks.

The profiles differ for float IQ because the embedded front end is integer
arithmetic ([numeric-profiles.md](numeric-profiles.md)); unsigned 8-bit IQ
converted as `(x - 127.4) / 128` always stays within its range.
`sonde_count_clipped_floats` lets a host count samples at the rails before
it pushes them.

## What the caller still guarantees

The library cannot check these, and a violation is not answered with -1:

- Every pointer is valid and as large as the call says: `count * 2`
  elements of the context's sample format for IQ, `count` floats for audio,
  `nbits` bits behind `sonde_radio_symbols.data`, `cap` elements for a
  snapshot array, `length` bytes of payload-ID text.
- The context is one that `sonde_context_create` returned and that has not
  been destroyed.
- The buffer holds the sample format the context was created with.
- The thread rules, the rule against destroying a context from its own
  callback, and the rules for the `release` callback of a retained push are
  kept ([threading-and-memory.md](threading-and-memory.md)).
- In a build without C++ exceptions, memory does not run out (same page).

## How this is tested

`tests/test_hostile_input.cpp` calls every entry point that takes samples,
a rate, a frequency or an enum field with values no radio produces: NaN,
infinities, the largest floats, absurd rates, integers that are no
enumerator. Every decoder lane is enabled, a callback is installed, and the
two snapshot calls are made after every block; the cases run with and
without the worker thread. It is built against both profiles (CTest
`hostile_input_1of2` and `hostile_input_2of2`, the two halves of the cases
against the profile the tree is built in, and `hostile_input_embedded`
against the twin), each with a time limit of 600 seconds (six times that
in a GCC sanitizer build) because what it looks for can also be a hang.

| Build | What the test shows |
|---|---|
| Any | the return values `sonde.h` gives; a retained buffer released exactly once; a rate of 0 meaning the configured rate; a context decoding the recordings of `testdata/` after samples that are not numbers |
| `-DSONDE_SANITIZE=ON` only | no value is converted to an integer it does not fit, and no arithmetic overflows |

The second row is the strict half. The file's own header says that a plain
build passes it with such a defect in the library, because the result of
such a conversion is then whatever the processor makes of it. The sanitizer
option builds the library and everything that links it with ASan and UBSan,
names `float-cast-overflow` explicitly, and stops at the first report. The
repository's CI workflow has a sanitizer job for each profile. Built that
way for this page with Apple Clang on arm64 macOS, all three passed.

What is not covered:

- The test uses fixed values and seeded pseudo-random buffers. It is not a
  fuzzer and does not search for inputs.
- It is about arguments and sample values. It does not hand crafted frame
  contents to `sonde_push_radio_symbols` (only an unknown type) or a
  malformed list to `sonde_set_horus_payload_ids`.
- Allocation failure is not part of it.
- Windows and MSVC are untested: the sanitizer option requires Clang or GCC.
- The caller-side guarantees above cannot be tested from inside the library.

The test suite as a whole is described in [testing.md](testing.md).
