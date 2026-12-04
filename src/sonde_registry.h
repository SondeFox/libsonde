// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 Clive Blackledge
//
// Per-sonde-type air-interface constants and a registry. Each entry captures
// the modulation, baud, sync header, and line coding needed for detection and
// demodulation. These are published air-interface protocol facts (sync words,
// symbol rates, line coding) for each radiosonde type.

#ifndef SONDE_REGISTRY_H
#define SONDE_REGISTRY_H

#include "types.h"

#include <string>
#include <vector>

namespace sonde {

// Line/byte coding applied after bit recovery.
enum class LineCoding {
    None,          // raw NRZ bits
    Manchester,    // DFM: 01->1, 10->0
    Differential,  // M10/M20: biphase-mark, 2 chips per data bit; the baud
                   // field is the CHIP rate and data bit = chipA ^ chipB
};

// Air-interface profile for one sonde type: identity, symbol rate, sync
// header, line coding, and frame length. Sync acceptance criteria are NOT
// part of the profile; each demod applies its own bit/chip-domain matching
// tolerance (see multi_demod.cpp / rs41_demod.cpp).
struct SondeProfile {
    Type type = Type::Unknown;
    const char* shortName = "?";
    const char* detectLabel = "?";     // short detection label, e.g. "RS41"
    int baudRate = 0;                  // symbols/sec
    const char* headerBits = nullptr;  // sync preamble, NRZ bit string
    int headerBitsLen = 0;             // strlen(headerBits)
    LineCoding lineCoding = LineCoding::None;
    int frameBytes = 0;                // expected frame length in bytes (0 if bit-level)
    const char* notes = "";
};

// The known profiles. Order matters only for the registry; detection tries all.
const std::vector<SondeProfile>& sondeProfiles();

// Look up a profile by type.
const SondeProfile* profileFor(Type t);

} // namespace sonde

#endif // SONDE_REGISTRY_H
