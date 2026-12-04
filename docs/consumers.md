# Who uses it

How the projects libsonde was written for take it in. Useful as worked
examples of the guides, and to know what a change to this repository has to
keep working.

## The SondeFox apps and embedded receivers

The SondeFox apps (Android, iOS, macOS) and the SondeFox embedded receivers
build the library from source, as every user must
([vendoring](guides/vendoring.md)): the phone and desktop apps in the
reference numeric profile, the embedded receivers in the embedded profile.
Comments in the sources that mention "the phone apps", "Tab5" or
"T-Display P4" refer to these builds.

What they rely on, and what a change here must therefore keep:

- the layout of the structs in `sonde.h` for a given API version;
- the reference profile's output on valid input, frame for frame: the
  golden vectors under `testdata/golden/` pin it for the AFSK and amateur
  lanes against the apps' own Kotlin decoders
  ([how it is tested](explanation/testing.md));
- `src/amateur_packets.h`, a header-only packet codec that the uploader
  library [`libsonde_app`](https://github.com/SondeFox/libsonde_app) also
  includes, and `tests/test_harness.h`, the header-only test harness that
  its tests are written with.

## `sdr-fox-node`

[`sdr-fox-node`](https://github.com/SondeFox/sdr-fox-node/tree/tracker) is
firmware for small ESP32 radio boards. On its branch `tracker` the firmware
can decode on the board, with libsonde as an ESP-IDF component
([ESP-IDF guide](guides/esp-idf.md)). libsonde is not part of that
repository. Its build looks for a checkout; the places that concern someone
with the public repositories are, in order:

1. `-DFOXNODE_LIBSONDE_DIR=/path/to/libsonde` on the build command line;
2. the environment variable `FOXNODE_LIBSONDE_DIR`;
3. a directory `libsonde` beside the `sdr-fox-node` checkout.

`-DFOXNODE_LIBSONDE_DIR=` (empty) leaves the decoder out. With a libsonde
found, the firmware looks for `libsonde_app` in the directory beside it,
under exactly that name, and with it gains SondeHub upload and its GPS
reader. So the layout that needs no option is three checkouts side by side:

```text
somewhere/sdr-fox-node
somewhere/libsonde
somewhere/libsonde_app
```

That is why both repositories keep their directory names in every guide:
ESP-IDF names a component after its directory, and `sdr-fox-node` asks for
the components `libsonde` and `libsonde_app` by name.

This page describes `firmware/CMakeLists.txt` of that branch as it was read
when the page was written. That repository's own documentation is the
authority on it.
