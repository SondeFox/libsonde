# Decode Horus Binary and openSTRATOkit RTTY payloads

How to turn on the two Amateur lanes of libsonde, give Horus Binary v1 / v2
payloads their callsigns, and read the payload identity from the telemetry.
It is for hosts that already push IQ to a context as in
[live-iq.md](live-iq.md).

These payloads are not radiosondes. `sonde.h` notes that SondeHub takes them
on its separate Amateur API, keyed by the payload callsign, which is why the
identity rules below differ from those for a radiosonde serial.

| Lane | Signal | Bit of `sonde_set_decoders` | `type` of its records |
|---|---|---|---|
| Horus Binary | 100 baud 4FSK, v1 / v2 / v3 packets | `SONDE_DECODERS_HORUS` (4) | `SONDE_TYPE_HORUS_V1`, `_V2`, `_V3` |
| openSTRATOkit RTTY | 300 baud, 610 Hz shift, the tracker's sentence | `SONDE_DECODERS_RTTY` (8) | `SONDE_TYPE_OPENSTRATOKIT` |

## 1. Turn the lanes on

Both lanes are off in every new context, and `enable_all_decoders` does not
turn them on. Call `sonde_set_decoders` with their bits. The call sets the
whole selection, so pass `rs41` and the other bits you want as well:

```c
    /* RS41 on, DFM and M10 / M20 on, plus the two Amateur lanes. */
    sonde_set_decoders(ctx, 1,
                       SONDE_DECODERS_FSK | SONDE_DECODERS_HORUS | SONDE_DECODERS_RTTY);

    /* One "id,callsign" per line; the host obtained this text itself. */
    static const char ids[] =
        "# Horus Binary v1 / v2 payload IDs\n"
        "300,TEST-V2\n"
        "61,LONG-CALLSIGN/EXAMPLE_0001\n";
    int assigned = sonde_set_horus_payload_ids(ctx, ids, sizeof ids - 1);
    if (assigned < 0) {
        /* Refused as a whole: the table that was in use stays in use. */
    }
```

`ctx` is a context from `sonde_context_create`; here `assigned` is 2. The
selection applies to every chain at its next pushed block and to chains
created later, and the call may come from any thread. A lane is allocated
only while its bit is set (`src/amateur_lanes.h`).

`sonde_replay --amateur` turns both lanes on. It has no option for a
payload-ID list. `payload.cf32` stands for a float32 IQ file of your own:

<!-- verify: skip (needs a recording the reader must supply) -->
```sh
build/cli/sonde_replay --input payload.cf32 --sample-rate 96000 --center 434200000 --amateur
```

## 2. Push channel IQ at the right frequency

- The lanes need IQ: `sonde_push_iq` or `sonde_push_iq_retained`.
  `sonde_push_fm_audio` does not feed them, so `sonde_replay --fm-audio`
  cannot decode these payloads either.
- Each lane listens at the chain's own frequency (the configured one,
  `sonde_set_frequency`, or a scan target), on any band. `sonde.h` gives the
  window in which a lane finds its tones: roughly +-4 kHz of that frequency
  for Horus Binary, roughly +-10 kHz for RTTY. Set the decode frequency
  within that distance of the signal.
- The one memory figure `sonde.h` gives: the RTTY lane keeps one second of
  channel IQ, about 200 kB in the embedded profile.

## 3. Give Horus v1 / v2 payloads their callsigns

A v1 or v2 packet carries a number, the payload ID (v1: 0..255, v2:
0..65535), not a callsign. `sonde_set_horus_payload_ids(ctx, text, length)`
loads the list that maps one to the other, as in the fragment above.

| Rule | Value |
|---|---|
| Line format | `id,callsign`; `#` comment lines and blank lines are ignored; no terminator is needed after `length` bytes |
| ID | decimal, 0..65535, each at most once |
| Callsign | 1 to 64 characters of `[A-Za-z0-9-/_]` |
| Size | at most 4096 entries and 262144 bytes; at least one entry |
| Result | the number of assignments; -1 when any rule is broken, and the previous table stays |
| Clearing | `text == NULL` or `length == 0` clears the table and returns 0 |

The list is checked as a whole: one bad line refuses all of it. The table
belongs to the context, is shared by all its chains, and a new one takes
effect for the next decoded packet; the call is thread-safe.

libsonde does no networking and ships no list: fetching the list and checking
that it is the right one is the host's job. Without a table exactly one
assignment resolves, the built-in one for ID 58
([`PROVENANCE.md`](../../PROVENANCE.md)). Every other v1 / v2 payload is still
decoded, with an empty `payload_callsign`.

When a table names an ID that was already heard under its placeholder, the
next packet arrives with the callsign, preceded by one
`SONDE_EVENT_TARGET_RENAMED` event whose `previous_serial` is the placeholder.

## 4. Take the identity from the payload fields

| Field | Horus v1 / v2 | Horus v3 | openSTRATOkit |
|---|---|---|---|
| `payload_callsign` | from the table; empty while the ID is unassigned | as transmitted | as transmitted |
| `payload_id` | the transmitted ID | -1 | -1 |
| `serial` | first 15 characters of the callsign, or the placeholder `HORUSV1-<id>` / `HORUSV2-<id>` | the callsign | first 15 characters of the callsign |
| `baud_rate` | 100 | 100 | 300 |
| `time_of_day_seconds` | transmitted UTC time of day | same, -1 when unknown, 86400 kept as sent | transmitted UTC time of day |

- Use `payload_callsign` as the identity, never `serial`: `serial` is cut to
  15 characters and may be a local placeholder.
- Do not upload a record whose `payload_callsign` is empty.
  `serial_confirmed` does not tell: it is 1 on every record of these types,
  the placeholder ones included.
- The modulation an uploader reports follows from `type`: "Horus Binary" or
  "RTTY".

All fields of these records are listed in
[telemetry.md](../reference/telemetry.md).

## 5. Mind the date

The packets carry a time of day and no date. `timestamp_utc_ms` is that time
on the day nearest the receiver's clock, so the host's system clock must be
set. It is 0 when the time of day is unknown or the clock reads before the
year 2000; the record is still emitted, with its `time_of_day_seconds`.

## 6. Upload from the original, not from the fields

`raw_frame_hex` holds the checksum-protected original: the Horus packet (22,
32, 48, 64, 96 or 128 bytes) or the ASCII bytes of the RTTY sentence.
`sonde.h` states that SondeHub's Amateur entry is built from that original,
not from the decoded fields, so an uploader keeps `raw_frame_hex` with each
record and derives what it sends from it. `src/amateur_packets.h` is the
header-only packet codec for that; the uploader library
<https://github.com/SondeFox/libsonde_app> shares it. A Horus v3 packet can
carry a `via` value, which arrives as the raw channel `horus_via`; its
meaning is commented in that header.

## What is tested, and what is not

There is no recording of either signal in this repository. The tests
synthesise their signals (`tests/amateur_signal.h`). The decoder table of
[`README.md`](../../README.md) lists one real Horus Binary v1 packet among
the packets they carry; [`PROVENANCE.md`](../../PROVENANCE.md) names it. The
three test programs run against both numeric profiles when the embedded twin
is built, which is the default with the tests.

| Test program | What it checks |
|---|---|
| `tests/test_amateur_equivalence.cpp` | against vectors made by the Kotlin decoders of the SondeFox apps ([file-formats.md](../reference/file-formats.md)): the payload-ID list parser, the Horus link layer, 3513 packet and 468 sentence vectors, and seven signal scenarios, on the scenario's own samples and through the whole pipeline at 250 kS/s and 96 kS/s with 25 kHz and 48 kHz channels |
| `tests/test_amateur_lanes.cpp` | through the C API: each lane answers only to its own bit; the payload fields for every identity shape; a refused and a cleared table; the placeholder rename; the date rule; hostile input to the receivers |
| `tests/test_amateur_leadin.cpp` | that decoding does not depend on what precedes the signal: silence, a DC level or noise of varying length, continuous transmissions and bursts |

Not tested here: either lane on a recording of a real transmission
([limits](../explanation/limits.md)), and this repository gives no
sensitivity figure for them. The RTTY lane emits a record only for a sentence
in the openSTRATOkit layout (`src/amateur_demod.cpp`); other RTTY telemetry
formats are not decoded.
