# Telemetry records

Reference for `sonde_telemetry`, the record of a `SONDE_EVENT_TELEMETRY`
event, and for `sonde_raw_channel`, `sonde_target_info` and
`sonde_scan_chain`, for authors of hosts and uploaders: what each field holds,
which value means "not decoded", which decoder fills it. Declarations:
[`include/sonde.h`](../../include/sonde.h); functions: [api.md](api.md). Copy
a record inside the callback: the next event overwrites it (`src/c_api.cpp`).

## Fields of `sonde_telemetry`

In declaration order. The last column is the value `sonde.h` gives for "not
decoded". `(0)` marks a field for which it names none: the record starts
zeroed (`src/c_api.cpp`, `src/types.h`), so a 0 there is "not decoded" or a
decoded zero, and the flags below tell which.

| Field | Type | Unit and meaning | Not decoded |
|---|---|---|---|
| `type` | `sonde_type` | the decoder that made the record | `SONDE_TYPE_UNKNOWN` |
| `serial` | `char[16]` | identity, NUL-terminated | `""` |
| `serial_confirmed` | `int` | 1 = the serial is verified | 0 |
| `subtype` | `char[16]` | model string the sonde itself broadcast | `""` |
| `frequency_hz` | `double` | Hz. No decoder measures it: the library writes the frequency the chain decodes at (`src/pipeline.cpp`) | (0) |
| `timestamp_utc_ms` | `int64_t` | Unix epoch, ms, from the sonde's clock | 0 |
| `gps_week`, `gps_tow_seconds` | `int`, `double` | GPS week; GPS time of week, s | (0) |
| `latitude_deg`, `longitude_deg`, `altitude_meters` | `double` | degrees, WGS84; m, as the sonde gives it, with no geoid correction by the library: above the WGS84 ellipsoid for RS41, above the geoid for SRS-C50, the height in the frame for the others | (0), or NaN from some decoders (below) |
| `speed_mps`, `heading_deg`, `climb_rate_mps` | `double` | horizontal ground speed, m/s; heading, degrees 0..360; climb, m/s, positive up | NaN from the AFSK and Amateur types, (0) otherwise |
| `temperature_c`, `humidity_pct`, `pressure_hpa`, `battery_v` | `float` | degrees C; percent relative humidity; hPa; V | NaN |
| `dew_point_c` | `float` | degrees C, Magnus inversion of temperature and humidity | NaN |
| `sats` | `int` | GNSS satellites used in the fix | -1 (0 is a decoded "no satellites") |
| `frame_counter` | `uint32_t` | the sonde's frame or packet counter | (0) |
| `snr_db`, `rssi_estimate` | `float` | dB, written by no decoder; the `rssi_dbm` given to `sonde_push_radio_symbols`, written by no other path | NaN |
| `frequency_error_hz` | `double` | Hz; the `freq_error_hz` given to `sonde_push_radio_symbols`, otherwise 0 | (0) |
| `crc_ok` | `int` | see "Flags" | 0 |
| `frame_corrected`, `correction_offset` | `int` | see "Flags"; frame offset of the repaired byte | 0; -1 |
| `position_epoch_complete` | `int` | see "Flags" | 0 |
| `raw_frame_hex` | `char[1040]` | the frame in upper-case hex, NUL-terminated | `""` |
| `raw_channels`, `raw_channel_count` | `sonde_raw_channel[12]`, `int` | name / value pairs of this frame (`SONDE_MAX_RAW_CHANNELS` = 12); how many are valid | count 0 |
| `payload_callsign` | `char[65]` | Amateur payload callsign in full, up to 64 of `[A-Za-z0-9-/_]` | `""` |
| `payload_id`, `baud_rate`, `time_of_day_seconds` | `int` | Horus v1 0..255, v2 0..65535; 100 (Horus Binary) or 300 (openSTRATOkit); transmitted UTC time of day, s | -1; 0; -1 |

## Flags

- `serial_confirmed`: 1 once the serial is verified: read from a
  CRC-protected frame, or (DFM) a repeated broadcast matched an earlier
  assembly. 0 means present but unconfirmed: fine for local display and
  keying. Uploads to public databases (SondeHub) must require it.
- `position_epoch_complete`: non-zero if and only if position and altitude
  were refreshed under the timestamp the record carries (one epoch, not a mix
  of two; DFM spreads a fix over several frames). Anything that publishes to
  an archive must require it.
- `frame_corrected`: non-zero if and only if the frame was accepted only
  after receiver-side error correction (the M10 / M20 single-byte repair). Its
  bytes are a reconstruction: a host should show or archive the fact.
  `serial_confirmed` is always 0 on such a frame.
- `crc_ok`: no comment in `sonde.h`. Every decoder sets it to 1 on each record
  it emits, after the check its protocol has. Only the failed M10 / M20 frames
  of `sonde_set_failed_frame_capture(1)` have 0, with `SONDE_TYPE_UNKNOWN`.

`sonde.h` also requires: `isfinite()` on the `float` measurements before
display or upload; no `sats` below 4 sent to SondeHub (omit the field); and for
an Amateur payload the identity from `payload_callsign`, no upload without
one, and the entry built from `raw_frame_hex`
([amateur-payloads.md](../guides/amateur-payloads.md)).

## Which decoder fills which field

From `src/*_decoder.cpp`, `src/afsk_lanes.cpp` and `src/amateur_lanes.cpp`.
"yes": on every record of the type; "-": never. Not in the tables: `gps_week`
and `gps_tow_seconds` (RS41 with the timestamp; M10 / M20, except the M10
variant with type byte 0xAF and M10 frames with zero satellites),
`dew_point_c` (RS41, with a humidity above 0), `pressure_hpa` of the first
table (iMet only, the paired PTU packet), `heading_deg` of the second (NaN).

| Field | RS41 | DFM | M10 / M20 | iMet-1 / iMet-4 | SRS-C50 |
|---|---|---|---|---|---|
| `type` | `RS41` | `DFM`; `DFM06` or `DFM17` once the serial format shows it; never `DFM09` | `M10`, `M20` | `IMET`; `IMET1` or `IMET4` with a confirmed serial | `SRSC50` |
| `serial` | up to 8 characters | empty until the serial channel assembled | 10 hex digits (M10), 6 (M20) | empty, then `IMET-` and 8 hex digits | empty, then `SC50` and 4 hex digits |
| `serial_confirmed` | 1 | 1 after a matching second assembly | 1, 0 on a repaired frame | 1 with a serial | 1 with a serial |
| `subtype` | model string from calibration subframe 0x21 of a confirmed frame | `DFM06`, `DFM17` with those types | - | - | - |
| `timestamp_utc_ms` | GPS time packet CRC valid | date and time channels accepted | GPS week and time of week, or (type byte 0xAF) date and time fields; 0 on an M10 frame with zero satellites | host clock at 2024 or later, 4 or more satellites; the date is the host's | date and time packets heard |
| `latitude_deg`, `longitude_deg`, `altitude_meters` | GPS position packet CRC valid, else 0 | yes (no record before latitude and longitude were seen); altitude once its channel passed the range gate | yes; NaN on an M10 frame with zero satellites | yes | yes (altitude above the geoid, `src/c50_decoder.h`) |
| `speed_mps`, `heading_deg`, `climb_rate_mps` | with position | with latitude, longitude, altitude | yes; 0 on an M10 frame with zero satellites | extended GPS packet only, else NaN | NaN |
| `temperature_c` | PTU packet CRC valid and temperature calibration confirmed | only a unit with serial slot 0xA (DFM17), from fresh counts | - | paired PTU packet | once heard, in range |
| `humidity_pct` | as temperature, plus humidity calibration and a valid GPS position | - | - | paired PTU packet, NaN outside 0..100 | once heard, in range |
| `battery_v` | yes | only a unit with serial slot 0xA | - | paired PTU packet | - |
| `sats` | with position | from the date channel, 1..48 | - | yes | once a GPS-quality packet was heard |
| `frame_counter` | yes (16 bit) | status channel (8 bit) | yes (8 bit) | number of the paired PTU packet | - |
| `position_epoch_complete` | 1 when the frame, GPS time and GPS position packets all pass | 1 when latitude, longitude and altitude were refreshed under the record's timestamp within 4 frame slots | 1 | 1 | 1 |
| `raw_frame_hex` | whole frame, de-whitened and corrected: 640 characters, up to 1036 | the 280-bit frame as received: 70 | frame as received, before a repair: 202 (M10), 140 (M20) | the GPS packet as received | empty |

An iMet record is one GPS packet and its paired PTU packet: the PTU packet
that follows the GPS packet, as the tracking network pairs them. The record is
emitted when that PTU packet arrives, so it comes up to a second after the GPS
packet. If that PTU packet is lost, the GPS packet is emitted when the next GPS
packet arrives or after 1200 demodulated bits (one second), with the latest
PTU packet heard before it and the identity already confirmed; its counter does
not vote on the identity. Before any PTU packet the PTU fields are NaN and
`frame_counter` is 0. The pairing decides the identity: the power-on instant
is the GPS time minus the paired counter, and pairing with the PTU packet
before the GPS packet put it one second late, which gave a serial the network
does not know.

A DFM record is an accumulator: a field holds the last accepted value until
its channel comes round again. With the decoder trust gates
([numeric-profiles.md](../explanation/numeric-profiles.md)) the DFM decoder
can require more for `position_epoch_complete`: date, time and position each
confirmed by a second value. A DFM `subtype` is one of the two values
above or empty; it is never a guess. An M10 frame with zero
satellites has `position_epoch_complete = 1` and a NaN position. The Amateur
types set `serial_confirmed` to 1, also with a placeholder serial.

| Field | Horus Binary v1 / v2 | Horus Binary v3 | openSTRATOkit RTTY |
|---|---|---|---|
| `type`, `subtype` | `HORUS_V1`, `HORUS_V2`; `V1`, `V2` | `HORUS_V3`; `V3` | `OPENSTRATOKIT`; empty |
| `serial` | first 15 characters of the callsign, or `HORUSV1-<id>` / `HORUSV2-<id>` | the callsign (1 to 15 characters) | first 15 characters of the callsign |
| `payload_callsign`, `payload_id` | callsign from the payload-ID table, else empty; the ID | callsign; -1 | callsign; -1 |
| `time_of_day_seconds` | yes | as sent, -1..86400 | yes |
| `timestamp_utc_ms` | the time of day on the day nearest the host clock; 0 with a clock before 2000 | same; 0 also for time of day -1 or 86400 | as v1 / v2 |
| `latitude_deg`, `longitude_deg`, `altitude_meters` | yes | latitude and longitude NaN when both are sent as 0; altitude NaN for its "unknown" value | yes |
| `speed_mps`, `climb_rate_mps` | speed; climb NaN | each when sent, else NaN | NaN |
| `temperature_c` | yes | external channel, when sent | when sent and usable |
| `humidity_pct`, `pressure_hpa` | - | when sent | humidity when sent and usable; no pressure |
| `battery_v` | yes | first voltage channel, when sent | when sent, 0..30 V |
| `sats` | yes | when sent | 0..99 |
| `frame_counter` | yes | yes | packet number |
| `position_epoch_complete` | 1 | 1 with position and altitude | 1 |
| `raw_frame_hex` | the packet: 22 (v1) or 32 (v2) bytes | the packet: 32, 48, 64, 96 or 128 bytes | the ASCII bytes of the sentence |

## Raw channels

`sonde_raw_channel` is `char name[24]` (NUL-terminated ASCII key) and
`double value`. A channel appears only on the frame that measured it.
Besides the keys in the table below there are `hdop` and `c50_type_code`
(SRS-C50), `horus_corrected_bits` and `horus_via` (Horus Binary), and five
`failed_...` keys on the records of the development tap; `sonde.h` describes
each.

| Key | Meaning (`sonde.h`) | Emitted by |
|---|---|---|
| `therm`, `ref_offset`, `ref_scale` | raw air-temperature measurement; low and high reference channels | RS41, DFM |
| `humid` | raw humidity measurement | RS41 |
| `press` | raw pressure measurement | RS41, only a unit that declares a pressure sensor |
| `r_ohm` | thermistor resistance the decoder derived | RS41, DFM |
| `cal_*` | calibration constants used | RS41: `cal_rf1`, `cal_rf2`; DFM: `cal_scale_ohm` |
| `dew_point_c` | bridged copy of the field, only when finite | RS41 |
| `frame_corrected`, `correction_offset` | bridged copies, only on a repaired frame | M10 / M20 |
| `burst_timer` | RS41 countdown; 65535 = confirmed inactive | RS41, once its subframe is confirmed |

## `sonde_target_info` and `sonde_scan_chain`

`sonde_get_active_targets` fills one `sonde_target_info` per target from its
latest record, most recently heard first: `type`, `serial` (the provisional
id `<TYPE>-<kHz>kHz` while there is no serial), `frequency_hz`,
`latitude_deg`, `longitude_deg`, `altitude_meters`, `snr_db` (NaN, as above)
and `last_updated_utc_ms` (the record's `timestamp_utc_ms`: the sonde's time,
not the time of reception). Targets are not aged out. `sonde_get_scan_chains`
fills one `sonde_scan_chain` per decode chain: `frequency_hz`, `ever_locked`,
`frames_decoded`, `samples_since_valid` (counted for every pushed block) and
`seconds_since_valid`, as commented in `sonde.h`.

## Lines printed by `sonde_replay`

From `cli/main.cpp`: one `[telemetry]` line per record, and a `[raw]` line
after it when the record has raw channels; with `--dump-frames`, one `FRAME`
line per record and a closing `END` line.

<!-- verify: run; expect 2 lines /^\[telemetry\]/ -->
```sh
build/cli/sonde_replay --input testdata/rs41_real_fm96k_i16.bin --fm-audio --int16 --sample-rate 96000
build/cli/sonde_replay --input testdata/rs41_real_fm96k_i16.bin --fm-audio --int16 --sample-rate 96000 --dump-frames
```

```text
[telemetry] serial=... confirmed=1 subtype=-- frame=111 crc=1 time=... lat=... lon=... alt=... speed=0.2 climb=-1.51 batt=3.10 sats=6 snr=-- T=-- RH=-- P=--
[raw] time=... therm=185214 ref_offset=132428 ref_scale=192062 humid=546704

FRAME n=0 type=1 serial=... conf=1 sub= fc=111 crc=1 pec=1 corr=0/-1 f=403500000 utc=... wk=... tow=... lat=... lon=... alt=... spd=... hdg=... clb=... T=nan RH=nan P=nan batt=3.0999999 dp=nan sats=6 snr=nan rssi=nan ferr=0 raw=therm:185214,ref_offset:132428,ref_scale:192062,humid:546704 hex=...
END pushed=164160 frames=2
```

In the first form `time` is `YYYY-MM-DDTHH:MM:SS.mmmZ`, and `--` stands for an
empty `subtype`, a `timestamp_utc_ms` of 0, a negative `sats` and a NaN in
`batt`, `snr`, `T`, `RH` or `P`; `lat` and `lon` have 6 decimals, `alt` and
`speed` 1, `climb` 2, raw values `%.9g`. A `FRAME` line prints every field up
to `frequency_error_hz` exactly (`%.17g` for `double`, `%.9g` for `float`),
then the raw channels and the whole `raw_frame_hex`, but not the four
Amateur fields (`payload_callsign`, `payload_id`, `baud_rate`,
`time_of_day_seconds`). `n` counts records from 0, `type` is the number of the
`sonde_type` value, `pec` is `position_epoch_complete`, `corr` is
`frame_corrected` / `correction_offset`. A `SONDE_EVENT_TARGET_RENAMED` event
prints the same line with the tag `RENAMED` and ` prev=<retired id>` before
`raw=`, without advancing `n`. `END` has the samples pushed and the record
count. Options: [sonde_replay.md](sonde_replay.md).
