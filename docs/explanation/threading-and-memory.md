# Threading and memory

This page explains which thread does what in libsonde, how the input queue
is bounded, who owns each buffer, and where memory is allocated. It is for
readers who put the library behind a capture thread or onto a device with
little memory. Signatures are in the [API reference](../reference/api.md).

## Two ways to run a context

`sonde_config.use_worker_thread` decides it when the context is created.
With a worker thread (the default) a push copies its block, queues a job and
returns; one thread per context runs the jobs in order. A synchronous
context has no queue and no thread: a push does all the work before it
returns. The decoding code is the same in both
([architecture.md](architecture.md)). A capture loop that must not block
wants the worker; a program that reads a file wants the synchronous mode,
because nothing paces it (see the queue below).

## The callback

| Context | Thread that calls `sonde_event_cb` |
|---|---|
| Worker thread | the worker, never the thread that pushed |
| Synchronous | the thread that is inside `sonde_push_...` at that moment |

A test program that compared thread identities in the callback confirmed
both rows. For the callback this means:

- It must copy what it keeps. The `sonde_event` is a local of the library;
  `telemetry` points at the one `sonde_telemetry` the context keeps for
  events, `serial` points into it, and `previous_serial` at a string in the
  context. The next event overwrites them, so they are valid until the
  callback returns and no longer. `sonde_telemetry` holds no pointers, so
  a struct assignment copies all of it. `chase` is NULL on every event sent.
- It must not destroy its own context: a worker cannot wait for itself.
- It must not call `sonde_flush`: on a worker-backed context the worker
  would wait for itself. It must not push into its own context either: on a
  synchronous context that re-enters a chain in the middle of a block. Treat
  the callback as a place to copy data out, and make every other call on the
  context from outside it.
- Its time is decoding time: on the worker a slow callback lets the queue
  fill, in a synchronous context it delays the push.
- It must not let a C++ exception escape. On the worker thread nothing
  catches it. In a synchronous context it leaves the context failed, as a
  push that ran out of memory does (below).

## Calls from other threads

| Call | What `sonde.h` states |
|---|---|
| `sonde_set_decoders`, `sonde_set_demod_rate`, `sonde_set_iq_dc_notch` | any thread, at any time, also while another thread pushes; takes effect at each chain's next block |
| `sonde_set_horus_payload_ids` | thread-safe; takes effect for the next decoded packet |
| `sonde_set_failed_frame_capture` | process-wide; any thread, at any time, with or without a context |
| `sonde_set_event_callback` | safe before streaming starts |

For the other control and snapshot calls no thread guarantee is given:
make them from the thread that pushes, or while no push is running. Set the
event callback before samples are pushed. Only one thread may push into a
context at a time.

## Destroying a context

A worker-backed context finishes every queued job first, so callbacks still
arrive during `sonde_context_destroy`, and the call waits for a callback in
progress (`tests/test_api.cpp`, `api_destroy_waits_for_in_flight_callback`).
It must not be called from that context's event callback or from a release
callback. For a synchronous context the caller makes sure no other thread is
inside a call or callback of that context. In either mode no push may run
concurrently with the destruction: leave it to the thread that owns the
context.

## The bounded queue

The queue holds jobs, one per push, and its limit is `kMaxQueue` = 64
(`src/context.h`). When a push finds 64 jobs waiting, `enqueueBounded`
(`src/context.cpp`) discards the oldest half, 32 jobs, as one contiguous gap
and then adds the new job. The push still returns 0.
`sonde_get_queue_overruns` returns the number of jobs discarded since the
context was created and never resets.

Half the backlog at once, and not the oldest block per push, because a
frame spans many blocks (the comment there gives about 25 for an RS41
frame): a block missing from every frame period damages every frame, while
one long gap costs only the frames it overlaps.
`tests/test_queue_policy.cpp` checks the rule and its reason.

The limit counts jobs, not samples, so the queue can hold 64 copies of
whatever block size the host pushes. A rising count means decoding is
slower than input, which otherwise looks the same as no signal. A source
without a clock overruns at once: a loop written for this page pushed
`testdata/dfm_real_iq250k_i16.bin` in blocks of 4096 samples without a
pause; on the machine it ran on, a worker-backed context discarded 128 of
the 168 jobs and gave no record, a synchronous one gave all nine.

## Who owns which buffer

| Push | Worker thread | Synchronous |
|---|---|---|
| `sonde_push_iq`, float | copied before the call returns | read in place |
| `sonde_push_iq`, int16 | reference profile: converted into a float copy; embedded profile: copied as int16 | reference profile: converted into a float copy; embedded profile: read in place |
| `sonde_push_fm_audio` | copied | read in place |
| `sonde_push_radio_symbols` | unpacked into a copy, one byte per symbol | the same |
| `sonde_push_iq_retained` | not copied; the library keeps the pointer | read in place |

After any of the first four returns, the buffer is the caller's again.
`sonde_push_iq_retained` avoids the copy and pays for it with a rule: the
buffer must stay unchanged until `release(user)` has run. With a non-NULL
`release` the call always takes one reference, and `release` runs exactly
once: after processing (on the worker, or before the call returns in a
synchronous context), when the queue discards the job (on the thread whose
push caused it, after the queue lock is dropped), during destruction, or at
once when the call is refused or memory runs out. A NULL `release` is
refused and nothing is taken. `release` must not throw, call into the same
context or destroy it. Only float contexts accept the call.
`tests/test_retained_input.cpp` checks these cases.

## Where memory is allocated

| When | What |
|---|---|
| `sonde_context_create` | the context with the event's `sonde_telemetry`; the first chain; the worker thread |
| `sonde_set_scan_targets` | one chain per new frequency, at most `SONDE_MAX_SCAN_CHAINS` (6); a frequency within 1 Hz of an existing chain keeps that chain |
| A chain's first block, or a change of rate or bandwidth | filters, lanes and scratch buffers, reused from then on |
| `sonde_set_decoders` | the AFSK and amateur lanes exist only while enabled |
| Each push to a worker-backed context | the copy of the block and the queue job |
| Each telemetry record | the record, and a target-store entry for a new serial; entries are not removed by age |

The source gives sizes in few places. `sonde_telemetry` is fixed by its
arrays (`raw_frame_hex[1040]`, twelve `sonde_raw_channel`,
`payload_callsign[65]`); `sizeof` gave 1696 bytes on a 64-bit build. The
RTTY lane keeps one second of channel IQ, which `sonde.h` puts at about
200 kB in the embedded profile.

## When memory runs out

`sonde.h` has the contract under "When memory runs out". In short:

| Build and place | What happens |
|---|---|
| C++ exceptions on (every host build), inside an API call | the call returns its error value and no exception leaves the library: `sonde_context_create` returns NULL, the `int` functions return -1, the two that fill an array return 0 |
| the same, a setter | -1, and nothing has changed |
| the same, a push on a context with a worker thread | -1, and the context is as it was: what failed was the copy for the queue |
| the same, a push on a context without a worker thread | -1, and the context has **failed**: the push stopped somewhere inside, before any decoder ran or with the decoders part-way through a block, and the library does not tell which. From then on every call that takes samples or symbols, and every `int` function that changes a setting, returns -1 and does nothing (`sonde_push_iq_retained` still runs its release; `sonde_set_event_callback` still replaces the callback, to no effect). The snapshot calls still answer. All that is left to do is `sonde_context_destroy` |
| on the worker thread itself, while it decodes | the program ends, in every build |
| C++ exceptions off (`-fno-exceptions`, the ESP-IDF default) | a failed allocation ends the program inside the call; no call returns an error for it and no context is ever marked failed |

The reason for the failed state is that a decoder interrupted in the middle
of a block cannot be trusted to continue, and the library cannot rewind it;
pushing a smaller block afterwards is not a way out.
A host that must survive memory pressure uses a worker-backed context, where
the allocation that can fail in the push is one copy and nothing is half
done.

`tests/test_retained_input.cpp` makes every allocation of a push, of a
create and of the allocating setters fail in turn, in both profiles.
