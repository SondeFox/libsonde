# Numeric profiles

libsonde is compiled in one of two numeric profiles, `reference` or
`embedded`. This page explains what the choice changes, why there are two,
and what may and may not be expected to agree between them. It is for
readers who choose a build for a device or compare the output of two builds.

## What a profile is

A profile is a compile-time choice made in `src/numeric_profile.h`: the macro
`SONDE_NUMERIC_PROFILE` is 0 (`SONDE_PROFILE_REFERENCE`) or 1
(`SONDE_PROFILE_EMBEDDED`), and the sources test `SONDE_EMBEDDED`. The whole
library is one or the other. There is no switch at run time, and `sonde.h`
has no call that reports which profile a library was built with.

The two profiles share the C API, the frame decoders, the error correction,
the checksums and the conversion of a frame to telemetry; that code is the
same source compiled with the same flags, so the per-frame arithmetic on
positions and calibration is the same. What differs is the signal path in
front of the frame decoders, and one set of acceptance rules (the trust
gates below).

## How a build selects one

| Build | Profile |
|---|---|
| CMake, default | reference |
| CMake with `-DSONDE_NUMERIC_PROFILE=embedded` | embedded; the target `sonde` carries the definition `SONDE_NUMERIC_PROFILE=1`. Any value other than `reference` or `embedded` stops the configuration |
| ESP-IDF component | embedded: `ESP_PLATFORM` is defined, and `numeric_profile.h` takes that as the default |
| Another build system | reference, unless every source file is compiled with `SONDE_NUMERIC_PROFILE=1` or `ESP_PLATFORM` is defined |

The CMake options are listed in
[cmake-options.md](../reference/cmake-options.md).

## What differs

| Stage | Reference | Embedded |
|---|---|---|
| Frequency shift and channel filter (`channelizer`) | double-precision recursive phasor; triangular FIR pre-decimator and windowed-sinc FIR | float phasor fused into an order-5 integer CIC, then a half-band FIR and a windowed-sinc FIR |
| int16 IQ input | converted to float once, then the float path | read by an integer mixer and CIC where the filter plan starts with a CIC; a vector kernel (`src/s3_dsp.S`) on ESP32-S3 |
| Channel sample rate | about 96 kHz | 48 kHz for channels up to 30 kHz wide, 96 kHz for wider ones, unless `sonde_set_demod_rate` asks otherwise |
| Discriminator (`pipeline.cpp`) | `std::atan2`, DC tracker in double | polynomial arctangent, float trackers, explicit fused multiply-adds |
| RS41 symbol timing (`rs41_demod`) | prefix sums in double | Q16 fixed-point prefix sums with wrap-around arithmetic |
| DFM lanes | sample-domain search in `multi_demod.cpp` | the integer lane of `dfm_lane_embedded` |
| M10 / M20 lanes | buffered audio, sliced per lane | streaming integrate-and-dump with a Q24 chip clock |
| AFSK lanes | fed the channel IQ, with their own double-precision discriminator | fed the discriminator audio |
| Amateur lanes (`amateur_demod`) | `double` | `float` |
| Decoder trust gates | off | on |

## Why there are two

The reference profile is the arithmetic that phones and desktops run:
double precision where it is convenient and the C library's functions.
Comments in `numeric_profile.h` and `tests/test_decoder_trust.cpp` state the
rule that work on the embedded profile leaves its output byte for byte as
it is.

The embedded profile exists for microcontrollers. Its rule, stated in the
same header, is no double-precision operation per sample, with a float and
fixed-point front end and demodulator; `channelizer.h` adds that the front
end calls no C math library function in steady state. It has a second aim,
stated in `channelizer.h` as well: every floating-point step is a single
IEEE operation or an explicit fused multiply-add in a fixed order, and
filter coefficients are computed without the C math library, so that a host
build of this profile reproduces the device's output bit for bit. That is
what makes it possible to test the embedded arithmetic on a desktop. No
test in this tree runs on a device, so the tree does not itself show that
equality.

Keeping both, instead of moving every platform to the embedded arithmetic,
leaves the reference output unchanged. A correction that has the same
effect in both belongs outside the profile guards, as the header says, so
that every platform gets it.

## The outputs are not expected to be identical

Different arithmetic makes different decisions on a marginal signal: the
two profiles do not correct the same bits and, close to the limit of what
can be decoded, do not decode the same frames. The trust gates add a second
difference that has nothing to do with arithmetic: the embedded profile
withholds RS41 records, and holds back DFM fields, that the reference
profile lets through.

`sonde_replay --dump-frames` and `sonde_replay_embedded --dump-frames`, run
on the four recordings in `testdata/` for this page, gave:

| Recording | Result |
|---|---|
| `rs41_real_fm96k_i16.bin` (FM audio) | identical dumps, 2 records |
| `dfm_real_fm96k_i16.bin` (FM audio) | identical dumps, 2 records |
| `dfm_real_iq250k_i16.bin` (IQ) | 9 records in each, with different raw frame bytes; `position_epoch_complete` set on 5 records by the reference build and on 1 by the embedded build |
| `dfm_real_serial_iq50k_i16.bin` (IQ) | 102 records from the reference build, 111 from the embedded build |

Two builds of the same profile are the ones to compare byte for byte. For
the reference profile across compilers and C libraries, this tree makes no
statement.

## What a caller sees

| Call or rule | Reference | Embedded |
|---|---|---|
| `sonde_set_decoders` | honoured | honoured |
| `sonde_set_demod_rate` | the value is range-checked, then ignored | honoured: 48000 (for channels up to 30 kHz wide) or 96000, 0 for the default; other values are not a supported configuration |
| `sonde_set_iq_dc_notch` | ignored, the notch stays on | honoured |
| Float IQ beyond full scale | taken as it is | outside the contract: the integer CIC is sized for \|I\|, \|Q\| <= 1 and wraps beyond it |
| `sonde_rs41_withheld_frames()` | not present | present, with C linkage, and not declared in `sonde.h` |

The sample rules are spelled out in [hostile-input.md](hostile-input.md);
the signatures are in the [API reference](../reference/api.md).

## Decoder trust gates

A checksum of 16 bits, or an error-correcting code that "corrects" a badly
damaged word into a different valid word, can let a wrong frame through. The
trust gates are extra acceptance rules for the fields where a wrong value
does most harm: the serial, the position and the time.

- RS41: a frame that Reed-Solomon could not correct, and whose identity
  rests on the checksum of its FRAME packet alone, is withheld until a
  further frame names the same serial.
- DFM: a serial assembled from a damaged configuration block is published
  only once it repeats. On a channel that already has two consistent
  values, a time, coordinate or altitude that is not physically consistent
  with the last one is held until the next value agrees with it, and
  `position_epoch_complete` requires date, time, latitude, longitude and
  altitude each to be corroborated in that way.

`SONDE_DECODER_TRUST_GATES` defaults to `SONDE_EMBEDDED`, so the gates are
on in the embedded profile and off in the reference profile. The header
calls this a change of radio-protocol behaviour and not of numerics; it is
tied to the embedded profile so that the reference output stays as it is.
The macro can be predefined by a build, but no CMake option sets it and the
tests here run the two default combinations only.
`tests/test_decoder_trust.cpp` is built for both: it asserts the gated
behaviour where the gates are on and records the ungated behaviour where
they are off.

## The embedded twin

A reference build that has the tests enabled also builds `sonde_embedded`
(option `SONDE_BUILD_EMBEDDED_TWIN`): a static library of the same sources
with `SONDE_NUMERIC_PROFILE=1`. Tests marked `TWIN` in
`tests/CMakeLists.txt` are compiled a second time against it and registered
as `<name>_embedded`; expectations that hold for one profile only are
guarded by `SONDE_EMBEDDED` in the test source. `sonde_replay_embedded` is
the replay tool linked against the twin. The twin is meant for host
development builds. The two archives define the same symbols, so a program
links one of them.
