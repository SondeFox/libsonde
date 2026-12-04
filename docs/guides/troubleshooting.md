# When it prints nothing

What to check when a recording or a live signal gives no telemetry and no
error. The library reports refusals with a return value, but a signal it
cannot decode is not an error: `sonde_replay` exits with status 0 and your
callback is simply not called.

Start with a recording that is known to decode, so that the build is not in
question:

<!-- verify: run; expect 9 lines /^\[telemetry\]/ -->
```sh
build/cli/sonde_replay --input testdata/dfm_real_iq250k_i16.bin --int16 --sample-rate 250000
```

Then go down this list with your own input.

| What you see | Likely cause | How to check |
|---|---|---|
| `sonde_replay` prints `replaying ... @ 48000 Hz` | `--sample-rate` is missing: 48000 is assumed | the first line the tool prints names the rate, the centre and the format it is using |
| the number after `done: pushed` is half or double what the file holds | wrong sample format: float where the file is 16-bit, or the reverse | a file of N bytes holds N/8 float IQ samples, N/4 16-bit IQ samples, N/2 unsigned 8-bit IQ samples |
| a DFM or M10 / M20 sonde is not decoded by your own program | a context made with `sonde_config_defaults` decodes RS41 only | set `enable_all_decoders`, or call `sonde_set_decoders`; `sonde_replay` enables DFM and M10 / M20 itself |
| iMet, SRS-C50, Horus Binary or RTTY is not decoded | those lanes are off by default, also in `sonde_replay` | `--afsk`, `--amateur`; in the API the bits `SONDE_DECODERS_AFSK`, `SONDE_DECODERS_HORUS`, `SONDE_DECODERS_RTTY` |
| Horus Binary or RTTY is not decoded from FM audio | they need channel IQ | push IQ |
| nothing from a wide IQ capture | the sonde is not at the centre of the capture | give the frequency the radio was tuned to as `--center` and the sonde's as `--freq`; in the API the fifth argument of `sonde_push_iq` and `sonde_set_frequency`. The sonde must be within half the sample rate of the centre |
| nothing, and `sonde_push_iq` returns -1 | a rate or frequency outside its range, a NULL buffer, a count of 0 | [the limits](../reference/api.md#limits) |
| a file decodes in `sonde_replay` but not in your program, which keeps the default worker thread | the file is pushed faster than it can be decoded and the queue drops most of it | `sonde_get_queue_overruns` rises; replay files with `use_worker_thread = 0`, as the examples do |
| live decoding stops and starts | the processor is too slow for the sample rate and the decoders enabled | `sonde_get_queue_overruns` keeps rising |
| RS41 frames arrive but temperature and humidity stay empty | their calibration comes in pieces over many frames | wait; position and serial do not need it |
| a DFM serial stays empty | a DFM spreads its serial over many frames | wait; `serial_confirmed` becomes 1 when it is verified |
| a serial is shown and `serial_confirmed` is 0 | the decoder has not verified it yet | do not publish such a record |

If the list does not explain it, the [bug form](https://github.com/SondeFox/libsonde/issues)
asks for what is needed to look into it: the input format, the two
frequencies, the exact command and the output of `--dump-frames`.
