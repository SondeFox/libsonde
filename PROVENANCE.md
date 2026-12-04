# Provenance

Where the code in this repository, the protocol facts in it and its test data
come from. This is an engineering record, not a legal opinion.

## Authorship

libsonde is the decoder core of the SondeFox apps and embedded receivers.

Third-party material in the source is limited to two things. The civil-date
routines in `src/civil_time.h` (and the inverse used by
`tests/dfm_quality_scene.h`) follow Howard Hinnant's public-domain date
algorithms `days_from_civil` and `civil_from_days`
(<https://howardhinnant.github.io/date_algorithms.html>). The NTC resistance
table in `src/dfm_decoder.cpp` is transcribed from the sensor's datasheet.
No other third-party source code is included in this repository.

## Sources of protocol facts

- **RS41, DFM, M10/M20 air interfaces** (sync words, symbol rates, line
  coding, frame layouts, whitening, CRC and FEC parameters): facts about the
  transmitters, and measurements of recordings.
- **Reed–Solomon** (`src/reed_solomon.*`): the textbook chain
  (Berlekamp–Massey, Chien search, Forney), with errors-and-erasures decoding
  from the classical algebra.
- **RS41 humidity** (`src/rs41_calibration.cpp`): derived from recordings of
  RS41-SG flights (fixtures of two of them are in `testdata/rs41_humidity`),
  the per-unit coefficients each sonde transmits, and
  published equations (standard atmosphere, Hyland–Wexler saturation vapour
  pressure). The calibration layout agrees with the one the BSD-3-Clause
  `ra-firmware` project documents.
- **DFM configuration detector** (`src/dfm_decoder.cpp`, `handleConf`):
  derived from measurements of DFM recordings; the survey is in the comments
  of that file.
- **DFM temperature**: the NTC resistance table is from the sensor's
  datasheet; the conversion was validated against operational soundings and
  community archive data. The method and its validation are published in
  <https://github.com/h3lix1/dfm17-temperature> (CC0).
- **M10/M20 frame check** (`src/m10_decoder.cpp`, `checkM10`): a table-driven
  GF(2)-linear form of the protocol's check function, anchored by a frame
  from a real transmitter.
- **SondeHub archive values**: several DFM field interpretations (satellite
  count, battery voltage, time layout, the meaning of the serial slot) were
  established by comparing raw channel values with what the SondeHub network
  archived for the same flights, and the scale constant of the DFM
  temperature conversion was fitted to archived temperatures of two flights.
  One RS41 field was located with the help of archived values, and the RS41
  humidity conversion was checked against them.
- **Embedded numeric profile, ESP32-P4 and ESP32-S3 front ends**: first-party
  DSP written from standard structures (CIC and half-band decimators, NCO,
  fast `atan2`) against the reference profile as oracle; `src/s3_dsp.S` uses
  Espressif's ESP32-S3 PIE instructions.
- **iMet-1 / iMet-4, SRS-C50, AFSK demodulator**: ported from the SondeFox
  apps' Kotlin decoders (first-party, not part of this repository). The
  SRS-C50 facts came from a reference decoder used with its author's
  permission and from a public firmware analysis; its tone frequencies and
  bit-clock tolerance were measured on a recording of one flight. The iMet
  identity (`IMET-XXXXXXXX`) is the identifier the SondeHub network uses for
  sondes that transmit no serial. SHA-256 is written from FIPS 180-4.
- **Horus Binary v1 / v2 / v3**: packet and modem facts from the Project
  Horus `horusdemodlib` wiki and from the `HorusBinaryV3.asn1` declaration in
  that repository (LGPL-2.1), read for its interface facts; ITU-T X.691 for
  the encoding rules. The Golay(23,12) code is standard mathematics. The
  interleaver and scrambler constants of each frame size were measured.
  The payload-ID list is not included; a host supplies it at run time. The
  one built-in payload name (ID 58) was provided with permission.
- **openSTRATOkit RTTY**: on-air format facts from the openSTRATOkit tracker
  firmware by the `@DevOK1RAJ` Team, code by OK1CDJ
  (<https://git.ok1kvk.cz/RAJlab/openSTRATOkit>), which its repository
  declares under Creative Commons Attribution 4.0
  (<https://creativecommons.org/licenses/by/4.0/>). No firmware code is
  included.

## Test data

The vector files say in their header that this document names the values
that are not synthetic. These are all of them:

- **The recordings and flight-derived files under `testdata/`** (four
  recordings, two RS41 calibration blobs, eight RS41 measurement vectors).
  They were provided to the project with permission for testing;
  `testdata/README.md` says what each file is. A calibration blob is as
  the sonde transmitted it and holds the identifiers sent in it: the
  sonde's serial and one more serial-shaped identifier. Tests that replay a recording
  assert what it decodes to: serial, time, position and sensor values.
- **The serial of the DFM17 in the 30 s recording** is reused as the serial
  of synthetic DFM scenes (`tests/dfm_quality_scene.h`,
  `tests/test_decoder_trust.cpp`, `tests/test_dfm_config.cpp`,
  `tests/test_other_sondes.cpp`, `tests/test_scan_chains.cpp`,
  `bench/dfm_lane_bench.cpp`).
- **DFM words observed on real flights**, as constants: configuration,
  measurement and date words in `tests/test_dfm_config.cpp` and
  `tests/test_other_sondes.cpp`.
- **One M10 frame** without a GPS fix (`tests/test_m10_checksum.cpp`,
  `tests/test_other_sondes.cpp`).
- **22 SRS-C50 packets of one flight** (`tests/test_afsk_lanes.cpp`); the
  three C50 scenarios of `testdata/golden/afsk/afsk_equivalence.tsv` carry
  values of that flight.
- **One Horus Binary v1 packet and its payload name** (ID 58): the packet in
  `bench/amateur_cost_bench.cpp` and in
  `testdata/golden/amateur/amateur_equivalence.tsv` (as sent, and with single
  fields edited); the name also in `src/horus_decoder.*`,
  `src/amateur_lanes.h` and `tests/test_amateur_lanes.cpp`.

The M10 frame, the SRS-C50 packets and the Horus packet were provided with
permission.

Everything else in the tests is built by the tests themselves
(`tests/*_frame_builder.h`, `tests/*_scene.h`, `tests/*_signal.h`). The RTTY
sentences in the Amateur vectors were typed for those vectors, with round
test positions; the payload names in them are invented, or `N0CALL`, the
placeholder for no callsign.

`testdata/golden/afsk` and `testdata/golden/amateur` are generated by test
code of the SondeFox apps (not part of this repository) that runs their
Kotlin decoders on deterministic synthetic signals. They hold the scenario
parameters, the packets and what the Kotlin decoders made of them, and
cannot be regenerated from this repository.
