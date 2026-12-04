// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 Clive Blackledge
//
// Sonde air-interface profiles: published protocol facts (sync words, symbol
// rates, line coding) per radiosonde type. RS41 constants from rs41_protocol.h.

#include "sonde_registry.h"
#include "rs41_protocol.h"

namespace sonde {

namespace {
// RS41: 64-bit header is the de-whitened preamble; the demod correlates the
// on-air (whitened) form, but the registered profile is the canonical header
// bit string.
const char* kRs41Header = "0000100001101101010100111000100001000100011010010100100000011111";
// DFM (DFM06/09/17): raw Manchester-encoded 32-bit header, decoded 0x45CF.
// (published DFM sync word).
const char* kDfmHeader = "10011010100110010101101001010101";
// M10/M20 share the 32-chip sync header (chip-level: the line coding is
// biphase-mark at 2 chips per data bit). This pattern is the transmitter's
// sync advanced by one chip, so its last chip doubles as the first chip of
// data cell 0.
const char* kM10Header = "10011001100110010100110010011001";
} // namespace

const std::vector<SondeProfile>& sondeProfiles() {
    static const std::vector<SondeProfile> profiles = {
        SondeProfile{
            Type::RS41, "RS41", "RS41", rs41::kBaudRate, kRs41Header, 64,
            LineCoding::None, 320,
            "GFSK 4800, 64-bit header, RS(255,231) + CRC-16 + 64-byte whitening",
        },
        SondeProfile{
            // Generic DFM: the air interface identifies the family only; the
            // subtype (06/09/17) is decided (or left generic) by the decoder.
            Type::DFM, "DFM", "DFM", 2500, kDfmHeader, 32,
            LineCoding::Manchester, 0, // 280 bits, bit-level frame
            "GFSK 2500, Manchester(01->1,10->0), Hamming(8,4)+interleave, 0x45CF",
        },
        SondeProfile{
            Type::M10, "M10", "M10", 9616, kM10Header, 32,
            LineCoding::Differential, 101,
            "GFSK 9616 chip/s, biphase-mark (2 chips/bit), no FEC, 16-bit checkM10; "
            "type bytes 0x9F/0x8F/0xAF",
        },
        SondeProfile{
            Type::M20, "M20", "M20", 9600, kM10Header, 32,
            LineCoding::Differential, 70,
            "GFSK 9600 chip/s, biphase-mark (2 chips/bit), no FEC, checkM10; "
            "type byte 0x20",
        },
    };
    return profiles;
}

const SondeProfile* profileFor(Type t) {
    for (const auto& p : sondeProfiles()) if (p.type == t) return &p;
    return nullptr;
}

} // namespace sonde
