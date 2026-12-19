// SPDX-License-Identifier: Apache-2.0
//
// Copyright (c) 2026 Clive Blackledge
//
// Not derived from any GPL-licensed source. See LICENSE and PROVENANCE.md.
//
// Provenance: ported from the SondeFox app's Kotlin sources (first-party, not
// part of this repository): ImetDecoder, ImetIdentity and ImetTelemetry (same
// packet layouts, identity derivation and trust gates; the Kotlin unit-test
// vectors are ported in tests/test_afsk_lanes.cpp). SHA-256 is written from
// FIPS 180-4. See PROVENANCE.md.
//
// Intermet iMet-1-RS / iMet-4: packet framer, field extraction and the
// synthetic "IMET-XXXXXXXX" identity.

#ifndef SONDE_IMET_DECODER_H
#define SONDE_IMET_DECODER_H

#include <cstddef>
#include <cstdint>
#include <limits>
#include <string>
#include <vector>

namespace sonde {
namespace imet {

// Decoded GPS packet. Velocity exists only in the extended packet (id 0x05);
// NaN marks a quantity the packet did not carry.
struct Gps {
    double latitude_deg = 0.0;
    double longitude_deg = 0.0;
    double altitude_meters = 0.0;
    int    num_sats = 0;
    int    hour = 0, minute = 0, second = 0;
    double speed_mps = std::numeric_limits<double>::quiet_NaN();
    double heading_deg = std::numeric_limits<double>::quiet_NaN();
    double climb_mps = std::numeric_limits<double>::quiet_NaN();
};

// Decoded PTU packet. Temperature at or below absolute zero and humidity
// outside 0..100 % are not measurements and are reported as NaN.
struct Ptu {
    int    packet_number = 0;
    double pressure_hpa = 0.0;
    double temperature_c = 0.0;
    double humidity_pct = 0.0;
    double battery_v = 0.0;
};

class FrameSink {
public:
    virtual ~FrameSink() = default;
    // `packet` is the CRC-valid packet as received, SOH through CRC.
    virtual void onImetGps(const Gps& gps, const uint8_t* packet, size_t len) = 0;
    virtual void onImetPtu(const Ptu& ptu) = 0;
    // Once per complete known packet candidate whose CRC was checked
    // (CRC-valid XDATA has no telemetry; failures still count).
    virtual void onImetFrameResult(bool /*crcOk*/) {}
};

// Packet framer and field extractor.
//
// Packets start with SOH (0x01) and a packet id, and end with a
// CRC-16/AUG-CCITT (poly 0x1021, init 0x1D0F, no reflection, no final xor)
// stored big-endian over everything before it:
//
//  - PTU (0x01, 14 bytes) / ePTU (0x04, 20 bytes): packet number u16 LE @2,
//    pressure u24 LE @4 (0.01 hPa), temperature s16 LE @7 (0.01 C), humidity
//    u16 LE @9 (0.01 %), battery u8 @11 (0.1 V).
//  - GPS (0x02, 18 bytes) / eGPS (0x05, 30 bytes): latitude / longitude as
//    little-endian IEEE-754 float32 @2 / @6, altitude u16 LE @10 with a
//    5000 m offset, satellite count u8 @12, then HH/MM/SS (@13 for GPS, @25
//    for eGPS). eGPS adds ENU velocity float32s east @13, north @17, up @21.
//  - XDATA (0x03): length = 3 + payload length (@2) + 2; CRC-checked, skipped.
//
// On a CRC failure the framer slips one byte and resumes hunting, so a
// corrupt packet cannot desynchronize the packets after it.
class FrameDecoder {
public:
    static constexpr int kSoh = 0x01;
    static constexpr int kPktPtu = 0x01;
    static constexpr int kPktGps = 0x02;
    static constexpr int kPktXdata = 0x03;
    static constexpr int kPktEptu = 0x04;
    static constexpr int kPktEgps = 0x05;

    // Fixed total length (SOH..CRC) per id; 0 for XDATA and unknown ids.
    static int packetLength(int id);
    // CRC-16/AUG-CCITT; crc16("123456789") == 0xE5CC.
    static uint16_t crc16(const uint8_t* bytes, size_t len);

    void pushByte(int b, FrameSink& sink);
    void reset() { len_ = 0; }

    uint64_t packetsOk() const { return packets_ok_; }
    uint64_t crcFailures() const { return crc_failures_; }

private:
    // Largest packet on the wire: XDATA with a 255-byte payload.
    static constexpr int kMaxPacket = 3 + 255 + 2;

    void hunt(FrameSink& sink);
    void parseGps(const uint8_t* p, bool extended, size_t len, FrameSink& sink);
    void parsePtu(const uint8_t* p, FrameSink& sink);

    uint8_t  buf_[2 * kMaxPacket] = {};
    int      len_ = 0;
    uint64_t packets_ok_ = 0;
    uint64_t crc_failures_ = 0;
};

// SHA-256 (FIPS 180-4) of `len` bytes.
void sha256(const uint8_t* data, size_t len, uint8_t out[32]);

// The synthetic identifier every receiving station derives independently:
//
//     power_on   = frame UTC time - elapsed seconds since power-on (the PTU
//                  counter for iMet-4, counter / 2 for iMet-1)
//     frequency  = transmit frequency to the nearest 100 kHz, half-to-EVEN
//     text       = strftime(power_on, "%Y-%m-%dT%H:%M:%SZ")
//                  + sprintf("%.3f MHz", frequency) + "SONDE"
//     identifier = "IMET-" + last 8 uppercase hex digits of SHA-256(text)
std::string identifier(int64_t powerOnEpochSeconds, double frequencyMhz);

// Nearest 100 kHz with exact ties to even: 402.25 -> 402.2, 402.35 -> 402.4.
double roundFrequencyMhz(double frequencyMhz);

// Complete the sonde's date-less HH:MM:SS with the receiver's date. Across
// midnight the date moves one day when the two disagree (receiver hour 00
// with sonde hour 23: previous day; receiver hour 23 with sonde hour 00:
// next day). False for out-of-range time fields.
bool frameEpochSeconds(int hour, int minute, int second,
                       int64_t receiverEpochMillis, int64_t& epochSeconds);

enum class Model { Undetermined, IMet1, IMet4 };

// One atomic identity / model decision: a concrete model is exposed only
// together with the consensus-confirmed identity derived under it.
struct IdentityResult {
    std::string serial;                 // empty = pending
    Model       model = Model::Undetermined;
    bool confirmed() const { return !serial.empty(); }
};

// Turns the packet stream into a trustworthy identity. Gates, all as in
// ImetIdentityTracker:
//
//  - GPS frames with fewer than kMinSats satellites, or out-of-range time
//    fields, never vote (a latched identity survives them).
//  - No identity before a PTU packet has supplied the counter.
//  - iMet-1 vs iMet-4 needs kTypeConsensusVotes matching cadence votes from
//    consecutive usable frame pairs: counter difference == elapsed seconds
//    is iMet-4, == twice the elapsed seconds is iMet-1; anything else decides
//    nothing.
//  - A candidate needs kConsensusVotes of the last kConsensusWindow.
//  - Once latched, power-on estimates within kPairingJitterSeconds are the
//    same session; a distant alternate, a counter restart or a contradicting
//    cadence quarantines the identity (pending) until
//    kReplacementConsensusVotes of kReplacementConsensusWindow agree on the
//    replacement, or the exact old candidate returns.
//  - A u16 counter wrap is extended, not mistaken for a restart.
class IdentityTracker {
public:
    static constexpr int kMinSats = 4;
    static constexpr int kConsensusWindow = 5;
    static constexpr int kConsensusVotes = 3;
    static constexpr int kTypeConsensusVotes = 2;
    static constexpr int kTypeConsensusWindow = 3;
    static constexpr int kReplacementConsensusWindow = 9;
    static constexpr int kReplacementConsensusVotes = 7;
    static constexpr int64_t kPairingJitterSeconds = 2;
    static constexpr int64_t kMinNewSessionSeparationSeconds =
        kPairingJitterSeconds + 1;

    // `frequencyMhz`: transmit frequency of this decode run (unquantised).
    explicit IdentityTracker(double frequencyMhz) : frequency_mhz_(frequencyMhz) {}

    void onPtu(int packetNumber);
    IdentityResult onGps(int numSats, int hour, int minute, int second,
                         int64_t receiverEpochMillis);
    // The latched identity and model, unless quarantined, without a vote:
    // for a GPS packet whose PTU packet was lost, so the counter of an older
    // PTU packet cannot be paired with it.
    IdentityResult current() const;

private:
    enum class Type { None, IMet1, IMet4 };
    struct Candidate {
        std::string id;
        int64_t     power_on = 0;
    };

    // Empty string = no identity for this frame.
    std::string resolveIdentity(int numSats, int hour, int minute, int second,
                                int64_t receiverEpochMillis);
    std::string latchedUnlessQuarantined() const {
        return replacement_quarantined_ ? std::string() : latched_id_;
    }
    Type observeCadence(int64_t epoch, int64_t counter);
    void recordTypeVote(Type vote);
    void resetCadenceInference();

    double frequency_mhz_;

    bool    have_counter_ = false;
    int     last_raw_counter_ = 0;
    int64_t counter_epoch_offset_ = 0;
    bool    provisional_counter_wrap_ = false;

    Type    type_ = Type::None;
    bool    have_cadence_ = false;
    int64_t cadence_epoch_ = 0;
    int64_t cadence_counter_ = 0;
    std::vector<Type> type_votes_;
    bool    cadence_quarantined_ = false;

    std::vector<Candidate> candidates_;
    std::vector<Candidate> replacement_candidates_;

    std::string latched_id_;            // empty = none
    Type    latched_type_ = Type::None;
    int64_t latched_power_on_ = 0;
    bool    replacement_quarantined_ = false;
    bool    counter_restart_quarantined_ = false;
};

} // namespace imet
} // namespace sonde

#endif // SONDE_IMET_DECODER_H
