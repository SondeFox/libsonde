# Scan: several frequencies at once, or a band

How to decode more than one frequency from one stream of IQ, and how to let
the library step through a band. Both work inside the passband you push:
the library retunes digitally, it cannot move the radio.

## Several frequencies at once: scan targets

`sonde_set_scan_targets` gives each frequency its own decode chain. All
chains are fed by every `sonde_push_iq`, each shifts its own frequency to
the centre, and each reports telemetry stamped with its frequency. At most
`SONDE_MAX_SCAN_CHAINS` (6) chains exist at once, because each one pays the
whole front-end cost at the input rate.

[`examples/scan_targets.c`](../../examples/scan_targets.c) does this with a
recording that has one sonde, 1190 Hz above the frequency the receiver was
tuned to, and asks for two empty frequencies as well:

<!-- include: examples/scan_targets.c -->
```c
    /* A target farther than half the sample rate from the pushed centre is
     * kept but never locks; a frequency outside the range is refused. */
    if (sonde_set_scan_targets(ctx, freqs, n_freqs) != 0) {
        fprintf(stderr, "a frequency was refused\n");
        sonde_context_destroy(ctx);
        return 2;
    }
```

<!-- verify: run -->
```sh
build/examples/example_scan_targets testdata/dfm_real_iq250k_i16.bin 250000 405800000 405750000 405801190 405860000
```

<!-- verify: stdout -->
```text
405750000 Hz: nothing, 0 frames
405801190 Hz: sonde, 9 frames
405860000 Hz: nothing, 0 frames
```

The last lines of that program read the state of each chain:

<!-- include: examples/scan_targets.c -->
```c
    sonde_scan_chain chains[SONDE_MAX_SCAN_CHAINS];
    const size_t got = sonde_get_scan_chains(ctx, chains, SONDE_MAX_SCAN_CHAINS);
```

`ever_locked`, `frames_decoded` and `seconds_since_valid` are what a
scanner decides with: a chain that locked and has a small
`seconds_since_valid` is decoding; one that never locked after a generous
wait can be given another frequency. Calling `sonde_set_scan_targets` again
keeps the chains whose frequency is still in the list, with their state,
and replaces the others. Pass the radio's centre frequency in every
`sonde_push_iq` (the fifth argument): the chains need it to know how far to
shift.

## One chain stepping through a band: a scan plan

`sonde_set_scan_plan` with `SONDE_SCAN_BAND` makes the decoder step from
`start_hz` to `stop_hz` in steps of `step_hz`, listening `dwell_ms` at each
step. A valid frame holds the sweep where it is; it moves on after several
seconds without frames. Dwell is counted in samples, not in clock time, so a
file replays the same way every time.

```c
sonde_scan_plan plan;
plan.mode = SONDE_SCAN_BAND;
plan.start_hz = 402.0e6;
plan.stop_hz = 404.0e6;
plan.step_hz = 10.0e3;
plan.dwell_ms = 400.0;
if (sonde_set_scan_plan(ctx, &plan) != 0) {
    /* refused: see the limits in the reference */
}
```

Steps farther than half the sample rate from the pushed centre cannot be
reached: to cover 2 MHz the radio must deliver at least 2 MS/s, or the host
must retune the radio and say so in the next push. `SONDE_SCAN_MANUAL`
returns to the one frequency set with `sonde_set_frequency`.

The tests of this repository check what the call accepts and refuses. No
test sweeps a plan onto a signal, so treat the sweep as less proven than
scan targets.

## Which to use

Scan targets when you know the candidate frequencies or can afford one
chain per channel of interest: nothing is missed while another channel is
being listened to. A scan plan when processor time allows only one chain.
A receiver that has to look at more spectrum than its sample rate covers
needs its own outer loop that retunes the radio.
