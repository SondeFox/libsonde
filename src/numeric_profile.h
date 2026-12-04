// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 Clive Blackledge
//
// Selects the numeric profile at compile time:
//   SONDE_PROFILE_REFERENCE (0): shipping phone/desktop numerics (double NCO,
//       exact atan2, double sums). Default on every host and phone build.
//   SONDE_PROFILE_EMBEDDED  (1): no per-sample double, float/fixed-point
//       front end and demod, P4 decimation split. Default on ESP_PLATFORM;
//       host builds can opt in with -DSONDE_NUMERIC_PROFILE=1 (CMake option
//       SONDE_NUMERIC_PROFILE=embedded) so CI tests both profiles.
// Algorithm fixes that are byte-identical in effect belong OUTSIDE these
// guards so every platform gets them.
#ifndef SONDE_NUMERIC_PROFILE_H
#define SONDE_NUMERIC_PROFILE_H

#define SONDE_PROFILE_REFERENCE 0
#define SONDE_PROFILE_EMBEDDED 1

#ifndef SONDE_NUMERIC_PROFILE
#  if defined(ESP_PLATFORM)
#    define SONDE_NUMERIC_PROFILE SONDE_PROFILE_EMBEDDED
#  else
#    define SONDE_NUMERIC_PROFILE SONDE_PROFILE_REFERENCE
#  endif
#endif

#define SONDE_EMBEDDED (SONDE_NUMERIC_PROFILE == SONDE_PROFILE_EMBEDDED)

// Decoder trust gates against false serials / positions / times (DFM FEC
// miscorrections, RS41 FRAME-CRC-only frames). A radio-protocol behaviour
// change, not a numeric one: it is enabled with the embedded profile only,
// so the reference profile's output stays byte-identical until the same
// gates have been reviewed for it.
#ifndef SONDE_DECODER_TRUST_GATES
#  define SONDE_DECODER_TRUST_GATES SONDE_EMBEDDED
#endif

// Stage cost counters for bring-up on a new target (off unless the build
// defines SONDE_STAGE_PROFILE): the host supplies sonde_prof_now() (a cycle
// counter) and reads sonde_prof[], cycles summed per stage.
#ifdef SONDE_STAGE_PROFILE
#include <stdint.h>
extern "C" uint32_t sonde_prof_now(void);
extern "C" uint64_t sonde_prof[8];
#define SONDE_PROF_BEGIN uint32_t sonde_prof_t_ = sonde_prof_now();
#define SONDE_PROF(i) do { const uint32_t n_ = sonde_prof_now(); sonde_prof[i] += (uint32_t)(n_ - sonde_prof_t_); sonde_prof_t_ = n_; } while (0)
#else
#define SONDE_PROF_BEGIN
#define SONDE_PROF(i) do { } while (0)
#endif

#endif // SONDE_NUMERIC_PROFILE_H
