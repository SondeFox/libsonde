# Changelog

What changed for a user of the library, newest first. Versions are the API
version of `include/sonde.h` (`SONDE_API_VERSION_MAJOR.MINOR.PATCH`); a
release is tagged `v` and that version. Before 1.0 a new minor version may
change a struct layout or the behaviour of a call: recompile everything that
includes the header.

## Unreleased

Nothing yet.

## 0.4.0

The first public version. Earlier version numbers were not published; the
notes for 0.2.0 and 0.3.0 at the top of `sonde.h` say how the structs grew.
The release date is added to this heading when the tag is made.

- **Decoders:** Vaisala RS41; Graw DFM (reported as DFM, DFM06 or DFM17;
  never as DFM09); Meteomodem M10 and M20; Intermet iMet-1 and iMet-4; Meteolabor SRS-C50; Horus Binary v1, v2
  and v3; openSTRATOkit RTTY.
- **Input:** IQ as 32-bit float or 16-bit integer, FM-discriminator audio,
  and hard symbols from a packet radio (RS41 and DFM).
- **Interface:** the C API of `include/sonde.h`, version 0.4.0. Numbers a
  caller hands over are range-checked at the boundary: the `SONDE_MIN_...`
  and `SONDE_MAX_...` macros name the ranges, a call with a value outside
  its range returns -1 and changes nothing, and `sonde_context_create`
  returns NULL for a configuration it cannot work with. In builds with C++
  exceptions a call that runs out of memory returns its error value.
- **Numeric profiles:** reference (host builds) and embedded (ESP-IDF
  builds, or `-DSONDE_NUMERIC_PROFILE=embedded`).
- **Tools:** `sonde_replay`; example programs under `examples/`, including
  an ESP-IDF project.
