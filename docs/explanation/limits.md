# Limits and known issues

What the library does not do, does not do well, or does not promise. Read
it before you build something that depends on it. The reasons for the
testing gaps are in [how it is tested](testing.md).

## Decoders

- **Reserved types.** `sonde_type` names RS92, iMet-54, LMS6, Meisei, MRZ
  and MTS01. There is no decoder for any of them.
- **RS41 temperature and humidity** appear only after the sonde's rotating
  calibration subframes have arrived with a valid checksum, which takes
  many frames. The humidity conversion uses GPS altitude for its pressure
  compensation. **RS41-SGP pressure is not converted**; the sensor's raw
  count is in the raw channels.
- **DFM subtype** is reported only where the decoder has evidence for it:
  `DFM06` (24-bit serial format) and `DFM17` (serial on slot 0xA);
  otherwise the type is the generic `SONDE_TYPE_DFM` with an empty
  `subtype`. No record is ever typed DFM09: the frames carry nothing that
  tells a DFM09 from a DFM17, so such a sonde is reported as DFM or as
  DFM17.
- **M10 / M20** have been seen by the tests only as synthetic frames and one
  real M10 frame without a GPS fix. Their single-byte error corrector is
  validated against injected errors only.
- **iMet, Horus Binary and RTTY** have only been run on signals the tests
  generate. One of the Horus Binary v1 packets in them is a real one; every
  other packet is synthetic. How iMet GPS and PTU packets are paired comes
  from comparing on-air iMet-4 frames, decoded by a decoder with the same
  packet layer, with the SondeHub archive; no iMet-1 was in that comparison.
- **iMet identity needs the host's clock** for the date: with a system clock
  before 2024 the frames are decoded but stay without a serial.
- **Horus Binary v1 and v2** carry a number, not a callsign. Without a
  payload-ID list from the host only one built-in assignment resolves.

## Interface

- **Five of the seven event types are never sent**: only
  `SONDE_EVENT_TELEMETRY` and `SONDE_EVENT_TARGET_RENAMED` are. Targets are
  not aged out of `sonde_get_active_targets`, and the `chase` member of an
  event is never set.
- **No compatibility promise before 1.0.** A new minor version can change a
  struct layout ([README](../../README.md#status-and-versioning)).
- **Memory exhaustion** is reported as a return value only in builds with
  C++ exceptions; without them (the ESP-IDF default), and on the worker
  thread in every build, it ends the program. A context without a worker
  thread is unusable after a push that ran out of memory
  ([threading and memory](threading-and-memory.md#when-memory-runs-out)).
- **A worker context drops input when it falls behind**, by design; feeding
  a file as fast as it can be read into a worker context loses most of it.
  Replay with `use_worker_thread = 0`.
- **IQ results depend a little on the block size.** The same samples pushed
  in blocks of another size are not processed identically; on a marginal
  signal the frame count can differ by some frames. For one sequence of
  block sizes the result is repeatable.
- **The band scan plan** has not been exercised by a test that finds a
  signal with it ([scanning](../guides/scanning.md)).

## `sonde_replay`

- A WAV input is read whole before decoding starts, also from a pipe: an
  endless stream has to be raw samples
  ([reference](../reference/sonde_replay.md#pipes)). RF64, BW64 and
  RIFX files are refused (exit status 2).
- A missing `--sample-rate` is not an error: 48000 is assumed, and a file
  at another rate decodes nothing with exit status 0.

## Build and platforms

- **No install target, no package file**; build it from source inside your
  project ([CMake guide](../guides/cmake.md)).
- **Windows / MSVC untested. Big-endian untested. Shared-library build
  untested.**
- **One vector code path** of the channel filter (`src/channelizer.cpp`) is
  compiled only by one exact Apple Clang Release build named in
  `CMakeLists.txt`. Every other compiler runs the portable path.
- **ESP-IDF**: built for `esp32c3` and `esp32s3` with ESP-IDF 5.5.5; other
  versions and targets are not built here. Stack depth, heap use and
  processor load on a microcontroller are not measured in this repository
  ([ESP-IDF guide](../guides/esp-idf.md)).

## Not a limit, but worth knowing

- The library does no networking and opens no device. Uploading what it
  decodes is another library's job:
  [`libsonde_app`](https://github.com/SondeFox/libsonde_app).
- `serial_confirmed` and `position_epoch_complete` exist because a decoder
  can be wrong. Anything that publishes telemetry must require both
  ([telemetry](../reference/telemetry.md)).
