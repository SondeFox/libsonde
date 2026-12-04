# The C API, by task

Every function, type, macro and enumerator of
[`include/sonde.h`](../../include/sonde.h), grouped by what a caller wants to
do. The header's comments are the authority; this page is checked against
the header name by name, so nothing is missing and nothing is invented. For
the fields of a telemetry record see [telemetry](telemetry.md).

## Conventions

- Functions that can fail return `int`: 0 for success, -1 for refusal. A
  refused call changes nothing (a refused retained push still runs `release`
  once). `sonde_context_create` returns NULL instead.
- Frequencies and rates are `double`, in Hz. Counts of IQ samples are counts
  of complex samples: the buffer holds twice as many numbers.
- A NULL context is refused (or gives 0 from the calls that return a count);
  it does not crash.
- A call that runs out of memory returns its error value, in builds with
  C++ exceptions, and a setter has then changed nothing. A push on a context
  without a worker thread that returns -1 for this reason leaves the context
  **failed**: every later push and setter returns -1, the snapshot calls
  still answer, and only destroying it is left
  ([threading and memory](../explanation/threading-and-memory.md#when-memory-runs-out)).
- `SONDE_API_VERSION_MAJOR`, `SONDE_API_VERSION_MINOR` and
  `SONDE_API_VERSION_PATCH` give the version of the header, 0.4.0.

## Limits

| Macro | Value | Applies to |
|---|---|---|
| `SONDE_MIN_SAMPLE_RATE_HZ` | 1000 | every sample rate, lower bound |
| `SONDE_MAX_SAMPLE_RATE_HZ` | 100 000 000 | every sample rate, upper bound |
| `SONDE_MAX_FREQUENCY_HZ` | 1e12 | a frequency to decode (0 to this); the centre of a pushed buffer (this in magnitude) |
| `SONDE_MAX_SCAN_STEPS` | 1 000 000 | `(stop_hz - start_hz) / step_hz` of a band scan plan |
| `SONDE_MAX_SCAN_DWELL_MS` | 3 600 000 | dwell of a band scan plan |
| `SONDE_MIN_DEMOD_RATE_HZ` | 8000 | a demodulator rate other than 0, lower bound |
| `SONDE_MAX_DEMOD_RATE_HZ` | 1 000 000 | a demodulator rate, upper bound |
| `SONDE_MAX_SCAN_CHAINS` | 6 | decode chains at once |
| `SONDE_MAX_RAW_CHANNELS` | 12 | raw channels in one telemetry record |

A value that is not a number, or outside its range, is refused.
[Values a caller hands over](../explanation/hostile-input.md) explains the
contract.

## Create and destroy

| | |
|---|---|
| `sonde_context` | the opaque handle of one receiver |
| `sonde_config` | what a context is created with: `use_worker_thread`, `input_sample_rate`, `center_frequency_hz`, `sample_format`, `enable_all_decoders`, `enable_rs41` |
| `sonde_sample_format` | `SONDE_SAMPLE_FLOAT32_IQ` (interleaved float I, Q) or `SONDE_SAMPLE_INT16_IQ` (interleaved 16-bit I, Q); fixed for the life of the context |
| `void sonde_config_defaults(sonde_config*)` | fills a configuration: worker thread on, float IQ, RS41 only, 3 MS/s, 403 MHz |
| `sonde_context sonde_context_create(const sonde_config*)` | a new context; NULL configuration means the defaults. Returns NULL for a sample format that is not one of the two, a sample rate or frequency outside its range, or when memory runs out |
| `void sonde_context_destroy(sonde_context)` | drains queued work, waits for a callback in flight, frees everything. Not from that context's own callback |

## Receive events

| | |
|---|---|
| `sonde_event_cb` | `void (*)(const sonde_event* evt, void* user)` |
| `void sonde_set_event_callback(sonde_context, sonde_event_cb, void* user)` | sets or clears the callback |
| `sonde_event` | `type`, `sonde_type`, `serial`, `telemetry`, `chase`, `frequency_error_hz`, `snr_db`, `dropped_samples`, `frames_decoded`, `previous_serial`. The pointers lead into the library's storage. `serial` is the record's `serial` field: an empty string, not NULL, until a serial is decoded |
| `sonde_event_type` | see below |
| `sonde_telemetry` | one decoded frame: [telemetry fields](telemetry.md) |
| `sonde_raw_channel` | a named raw measurement inside a telemetry record |
| `sonde_chase_state` | the struct behind `chase`: user and target position, distance, bearing, landing estimate |

| Event | Meaning | Sent |
|---|---|---|
| `SONDE_EVENT_TELEMETRY` | a decoded frame; `telemetry` is set | yes |
| `SONDE_EVENT_TARGET_RENAMED` | a target that was known by a provisional identifier has shown its serial; `serial` is the real one, `previous_serial` the retired identifier | yes |
| `SONDE_EVENT_SIGNAL` | a candidate signal | declared, not sent |
| `SONDE_EVENT_FRAME` | a raw frame with its checksum status | declared, not sent |
| `SONDE_EVENT_STATS` | decoder statistics | declared, not sent |
| `SONDE_EVENT_LOST_TARGET` | a target aged out | declared, not sent |
| `SONDE_EVENT_PREDICTION` | a landing prediction | declared, not sent |

Which thread calls the callback, and what it may do:
[threading and memory](../explanation/threading-and-memory.md).

## Push samples

| | |
|---|---|
| `int sonde_push_iq(sonde_context, const void* complex_samples, size_t count, double sample_rate, double center_frequency_hz)` | IQ in the configured format. `sample_rate` 0 means the configured rate. A centre that is not above 0 means the buffer is centred on the frequency being decoded. How the stream is cut into blocks matters to the result (below). Returns -1 for a NULL context or buffer, a count of 0, a rate or centre outside its range, when memory runs out, and for a context that has failed |
| `sonde_iq_release_cb` | `void (*)(void* user)` |
| `int sonde_push_iq_retained(sonde_context, const float* complex_samples, size_t count, double sample_rate, double center_frequency_hz, sonde_iq_release_cb release, void* user)` | float IQ without a copy: the buffer must stay unchanged until `release(user)` runs, which happens exactly once whatever the outcome. A NULL `release` is refused without taking ownership. Float contexts only |
| `int sonde_push_fm_audio(sonde_context, const float* samples, size_t count, double sample_rate)` | FM-discriminator audio in radians per sample. The rate must be given and in range. A sample that is not a number counts as silence; the reference profile clips a sample outside -32768 <= x < 32768. Does not feed the Horus and RTTY lanes |
| `int sonde_flush(sonde_context)` | blocks until the worker is through with everything pushed before the call: processed, or shed by the overrun policy, and a retained input among it released either way. Returns at once for a context without a worker thread. Not from the event callback, and not while holding a lock that a release callback takes. Its use: after the last push of a file or capture, to have every frame of it reported before going on |

**Block size.** Parts of the receiver work on the block in hand, so the
same IQ samples pushed in blocks of another size are not processed
identically. The result is repeatable for the same sequence of block sizes;
on a marginal signal the number of frames decoded can differ by some frames
between one block size and another. FM audio does not depend on the block
size in this way.

## Choose what to decode

| | |
|---|---|
| `int sonde_set_frequency(sonde_context, double frequency_hz)` | the frequency to decode, 0 to `SONDE_MAX_FREQUENCY_HZ`. When it differs from the centre of the pushed buffer the decoder shifts digitally, up to half the sample rate |
| `int sonde_set_channel_bandwidth(sonde_context, double bandwidth_hz)` | total width of the channel filter; clamped to 4 kHz .. 96 kHz, default 48 kHz. -1 for NaN |
| `int sonde_set_decoders(sonde_context, int rs41, int others)` | which decoder families run. `rs41` gates RS41. `others` is a set of bits: `SONDE_DECODERS_FSK` (DFM and M10 / M20), `SONDE_DECODERS_AFSK` (iMet-1 / iMet-4 and SRS-C50), `SONDE_DECODERS_HORUS` (Horus Binary), `SONDE_DECODERS_RTTY` (openSTRATOkit RTTY). Overrides the configuration's `enable_all_decoders` and `enable_rs41` |
| `int sonde_set_horus_payload_ids(sonde_context, const char* text, size_t length)` | the list that names Horus Binary v1 / v2 payloads, one `id,callsign` per line. Returns the number of assignments, 0 after clearing (NULL or length 0), -1 for a list it refuses as a whole |

`sonde_type` names what a record was decoded as:

| Enumerator | Decoder |
|---|---|
| `SONDE_TYPE_UNKNOWN` | none |
| `SONDE_TYPE_RS41` | Vaisala RS41 |
| `SONDE_TYPE_DFM`, `SONDE_TYPE_DFM06`, `SONDE_TYPE_DFM09`, `SONDE_TYPE_DFM17` | Graw DFM. `SONDE_TYPE_DFM06` and `SONDE_TYPE_DFM17` when the serial format shows the generation, otherwise `SONDE_TYPE_DFM`. `SONDE_TYPE_DFM09` is accepted as input to `sonde_push_radio_symbols` but never reported |
| `SONDE_TYPE_M10`, `SONDE_TYPE_M20` | Meteomodem M10, M20 |
| `SONDE_TYPE_IMET`, `SONDE_TYPE_IMET1`, `SONDE_TYPE_IMET4` | Intermet iMet; `SONDE_TYPE_IMET` while the model is not decided |
| `SONDE_TYPE_SRSC50` | Meteolabor SRS-C50 |
| `SONDE_TYPE_HORUS_V1`, `SONDE_TYPE_HORUS_V2`, `SONDE_TYPE_HORUS_V3` | Horus Binary |
| `SONDE_TYPE_OPENSTRATOKIT` | openSTRATOkit RTTY |
| `SONDE_TYPE_RS92`, `SONDE_TYPE_IMET54`, `SONDE_TYPE_LMS6`, `SONDE_TYPE_MEISEI`, `SONDE_TYPE_MRZ`, `SONDE_TYPE_MTS01` | reserved: no decoder |

## Scan

| | |
|---|---|
| `int sonde_set_scan_targets(sonde_context, const double* freqs_hz, size_t n)` | replaces the set of frequencies decoded at once, one chain each, at most `SONDE_MAX_SCAN_CHAINS`. A frequency already in the set keeps its chain and state. `n` 0 decodes nothing |
| `size_t sonde_get_scan_chains(sonde_context, sonde_scan_chain* out, size_t cap)` | copies the state of each chain, in the order of the last set call; returns how many |
| `sonde_scan_chain` | `frequency_hz`, `ever_locked`, `frames_decoded`, `samples_since_valid`, `seconds_since_valid` |
| `int sonde_set_scan_plan(sonde_context, const sonde_scan_plan* plan)` | installs a scan plan; a refused plan leaves the installed one in place |
| `sonde_scan_plan` | `mode`, `start_hz`, `stop_hz`, `step_hz`, `dwell_ms` |
| `sonde_scan_mode` | `SONDE_SCAN_MANUAL`: stay on the set frequency; the four numbers are not used. `SONDE_SCAN_BAND`: step from `start_hz` to `stop_hz` |

How to use them: [scanning](../guides/scanning.md).

## Inspect

| | |
|---|---|
| `size_t sonde_get_active_targets(sonde_context, sonde_target_info* out, size_t cap)` | copies up to `cap` tracked targets; returns how many |
| `sonde_target_info` | `type`, `serial`, `frequency_hz`, `latitude_deg`, `longitude_deg`, `altitude_meters`, `snr_db`, `last_updated_utc_ms` |
| `uint64_t sonde_get_queue_overruns(sonde_context)` | input blocks dropped because the worker could not keep up; only ever rises |

## Embedded receiver controls

These may be called from any thread at any time.

| | |
|---|---|
| `int sonde_set_demod_rate(sonde_context, double hz)` | demodulator rate: 0 for the default, else `SONDE_MIN_DEMOD_RATE_HZ` .. `SONDE_MAX_DEMOD_RATE_HZ`; 48000 and 96000 are the supported choices. Honoured by the embedded profile, ignored by the reference profile |
| `int sonde_set_iq_dc_notch(sonde_context, int enabled)` | the DC notch ahead of the discriminator, on by default. Honoured by the embedded profile, ignored by the reference profile |

`sonde_set_decoders` (above) belongs to the same group and is honoured by
both profiles.

## Packet-radio input

| | |
|---|---|
| `sonde_radio_symbols` | one frame of hard symbols captured by a packet radio after its own sync match: `struct_size`, `type`, `data`, `nbits`, `inverted`, `freq_error_hz`, `rssi_dbm`, `time_us` |
| `int sonde_push_radio_symbols(sonde_context, const sonde_radio_symbols* in)` | hands one RS41 or DFM frame to that type's frame decoder, with the same trust gates as the sample paths. -1 for too few bits or a type without such a path |

## Helpers for a host's own front end

| | |
|---|---|
| `size_t sonde_count_clipped_floats(const float* samples, size_t float_count)` | how many values have a magnitude of 0.99 or more; infinities count, NaN does not |
| `int sonde_centered_afsk_process(sonde_centered_afsk_state* state, const sonde_centered_afsk_config* config, const float* iq, size_t input_float_count, size_t n_complex, float* imet, size_t imet_float_capacity, float* c50, size_t c50_float_capacity)` | the exact boxcar decimators of the iMet and SRS-C50 lanes as a synchronous call that keeps nothing but `state` |
| `sonde_centered_afsk_config` | the four decimation factors |
| `sonde_centered_afsk_state` | the caller-owned state, all zero at the start |

## Development tap

| | |
|---|---|
| `void sonde_set_failed_frame_capture(int enabled)` | when on, M10 / M20 frames that fail their checksum are reported through the callback with `crc_ok` 0 and type `SONDE_TYPE_UNKNOWN`, for offline analysis. Off by default; one switch for the whole process |
