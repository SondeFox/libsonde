// SPDX-License-Identifier: Apache-2.0
//
// Copyright (c) 2026 Clive Blackledge
//
// Not derived from any GPL-licensed source. See LICENSE and PROVENANCE.md.
//
// Provenance: ported from the SondeFox app's Kotlin horus package (first-party,
// not part of this repository): HorusFrameProfiles, HorusV1Frame,
// HorusV1Packet, HorusV2Packet, HorusPacketDecoder and HorusFrameCollector.
// See PROVENANCE.md.
//
// Horus Binary link layer and packets:
//
//   dibits -> FrameCollector (16-bit sync 0x2424, <= 1 bit wrong, overlapping
//             candidates, every supported frame length tried in turn)
//          -> L2 (de-interleave, de-whiten, Golay(23,12) with up to three
//             corrected bits per word)
//          -> decodePacket (V1: 22 bytes; V2: 32 bytes; V3: 32..128 bytes;
//             the packet checksum and grammar establish the version)

#ifndef SONDE_HORUS_DECODER_H
#define SONDE_HORUS_DECODER_H

#include <cstddef>
#include <cstdint>
#include <functional>
#include <string>

namespace sonde {
namespace horus {

enum class Version { V1 = 1, V2 = 2, V3 = 3 };

// One independently qualified fixed-length link-layer contract.
struct L2Profile {
    int raw_bytes;
    int wire_bytes;
    int interleave_multiplier;
    int final_word_data_bits;
    int final_word_shift;

    int rawBits() const { return raw_bytes * 8; }
    int wireBits() const { return wire_bytes * 8; }
    int words() const { return (rawBits() + 11) / 12; }
    int paddingBits() const { return wireBits() - rawBits() - words() * 11; }
    int finalVirtualPaddingMask() const {
        return 0xfff ^ (((1 << final_word_data_bits) - 1) << final_word_shift);
    }
};

constexpr int kProfileCount = 6;
constexpr int kMaxWireBytes = 247;
constexpr int kMaxRawBytes = 128;
// V1, 32, 48, 64, 96 and 128 raw bytes, in the order the collector tries them.
extern const L2Profile kProfiles[kProfileCount];
const L2Profile* profileForRawBytes(size_t size);

// De-interleaves, de-whitens and Golay-corrects one wire frame into
// profile.raw_bytes bytes. False when the unprotected padding is not zero or
// the shortened final word does not repair to its virtual padding. A perfect
// code can miscorrect more than three errors: the caller must still check the
// packet checksum and grammar.
bool l2Decode(const uint8_t* wire, size_t wire_len, const L2Profile& profile,
              uint8_t* raw, int* corrected_bits);
// Mathematical transmitter, used only by the synthetic tests.
bool l2Encode(const uint8_t* raw, size_t raw_len, const L2Profile& profile,
              uint8_t* wire);

// Payload-ID registry lookup (V1 / V2 carry a number, not a callsign).
// Returns true and fills `callsign` when the ID is assigned.
using PayloadIdLookup = std::function<bool(int id, std::string& callsign)>;
// The sole built-in assignment (HorusPayloadIds.callsign): 58 -> 9A4AM-4FSK.
bool builtinPayloadId(int id, std::string& callsign);

// One complete checksum-valid packet. Absent values are NaN / -1.
struct Packet {
    Version version = Version::V1;
    int     payload_id = -1;          // V1: 0..255, V2: 0..65535, V3: none
    bool    has_callsign = false;     // V1/V2: registry; V3: in the packet
    std::string callsign;
    int     frame_counter = 0;
    int     hour = -1, minute = -1, second = -1;
    int     time_of_day = -1;         // seconds; V3 keeps 86400 as transmitted
    bool    has_position = false;
    double  latitude_deg = 0.0, longitude_deg = 0.0;
    bool    has_altitude = false;
    double  altitude_m = 0.0;
    bool    has_speed = false;        double speed_mps = 0.0;
    int     satellites = -1;
    bool    has_temperature = false;  double temperature_c = 0.0;
    bool    has_battery = false;      double battery_v = 0.0;
    bool    has_climb = false;        double climb_mps = 0.0;
    bool    has_pressure = false;     double pressure_hpa = 0.0;
    bool    has_humidity = false;     double humidity_pct = 0.0;
    int     via = -1;
    bool    upload_allowed = true;
    int     corrected_bits = 0;
    uint8_t raw[kMaxRawBytes] = {0};
    size_t  raw_len = 0;
};

// HorusPacketDecoder.decode. `lookup` may be empty (built-in table only).
bool decodePacket(const uint8_t* bytes, size_t len, int corrected_bits,
                  const PayloadIdLookup& lookup, Packet* out);

class PacketSink {
public:
    virtual void onHorusPacket(const Packet& packet) = 0;
    virtual void onHorusRejected() = 0;

protected:
    ~PacketSink() = default;
};

// A fixed-size dibit ring supports overlapping sync candidates: a sync inside
// a payload cannot erase that payload, and a damaged short frame cannot hide
// the next frame while a longer-length candidate is still being examined.
class FrameCollector {
public:
    static constexpr int kMaxCandidates = 16;

    void reset();
    void push(int symbol, const PayloadIdLookup& lookup, PacketSink& sink);
    int pendingCandidates() const { return n_candidates_; }

private:
    struct Candidate {
        int64_t start;
        int     profile_index;
    };
    static constexpr int kRing = kMaxWireBytes * 4;

    uint8_t   ring_[kRing] = {0};
    Candidate candidates_[kMaxCandidates] = {};
    int       n_candidates_ = 0;
    int64_t   sequence_ = 0;
    unsigned  sync_ = 0;
    int       sync_bits_ = 0;
};

} // namespace horus
} // namespace sonde

#endif // SONDE_HORUS_DECODER_H
