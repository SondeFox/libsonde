# Examples

Each program is one file that uses only `include/sonde.h`. A top-level build
compiles them into `build/examples/` and the test suite runs the first four
on the recordings in `testdata/`.

| File | What it shows | Run it |
|---|---|---|
| `decode_iq.c` | the smallest complete decoder: 16-bit IQ from a file, a line per record | `build/examples/example_decode_iq testdata/dfm_real_iq250k_i16.bin 250000` |
| `decode_fm_audio.c` | FM-discriminator audio, and testing a measurement for NaN before use | `build/examples/example_decode_fm_audio testdata/rs41_real_fm96k_i16.bin 96000 10000` |
| `scan_targets.c` | several frequencies of one passband at once | `build/examples/example_scan_targets testdata/dfm_real_iq250k_i16.bin 250000 405800000 405750000 405801190 405860000` |
| `decode.cpp` | the C API from C++: a context in a smart pointer, the callback bridged to a member function | `build/examples/example_decode_cpp testdata/dfm_real_iq250k_i16.bin 250000` |
| `esp-idf/` | a minimal ESP-IDF project with libsonde as a component | `idf.py -C examples/esp-idf set-target esp32c3 build` |

The guides under `docs/` walk through them.
