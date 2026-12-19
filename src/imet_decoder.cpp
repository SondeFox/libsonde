// SPDX-License-Identifier: Apache-2.0
//
// Copyright (c) 2026 Clive Blackledge
//
// Not derived from any GPL-licensed source. See LICENSE and PROVENANCE.md.
//
// Provenance: see imet_decoder.h.

#include "imet_decoder.h"

#include "civil_time.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>

namespace sonde {
namespace imet {

namespace {

constexpr double kPi = 3.14159265358979323846;

inline double leFloat(const uint8_t* p) {
    const uint32_t bits = static_cast<uint32_t>(p[0]) |
                          (static_cast<uint32_t>(p[1]) << 8) |
                          (static_cast<uint32_t>(p[2]) << 16) |
                          (static_cast<uint32_t>(p[3]) << 24);
    float f;
    std::memcpy(&f, &bits, sizeof(f));
    return static_cast<double>(f);
}

// Floor division / modulus for the epoch arithmetic.
inline int64_t floorDiv(int64_t a, int64_t b) {
    int64_t q = a / b;
    if ((a % b != 0) && ((a < 0) != (b < 0))) --q;
    return q;
}

// Nearest integer with exact .5 ties to EVEN (java.lang.Math.rint): the
// 100 kHz quantisation contract depends on banker's rounding.
double rintHalfEven(double x) {
    const double fl = std::floor(x);
    const double diff = x - fl;
    bool up;
    if (diff > 0.5) up = true;
    else if (diff < 0.5) up = false;
    else up = std::fmod(fl, 2.0) != 0.0;
    return up ? fl + 1.0 : fl;
}

// --- SHA-256 (FIPS 180-4) --------------------------------------------------

constexpr uint32_t kSha256K[64] = {
    0x428a2f98, 0x71374491, 0xb5c0fbcf, 0xe9b5dba5, 0x3956c25b, 0x59f111f1,
    0x923f82a4, 0xab1c5ed5, 0xd807aa98, 0x12835b01, 0x243185be, 0x550c7dc3,
    0x72be5d74, 0x80deb1fe, 0x9bdc06a7, 0xc19bf174, 0xe49b69c1, 0xefbe4786,
    0x0fc19dc6, 0x240ca1cc, 0x2de92c6f, 0x4a7484aa, 0x5cb0a9dc, 0x76f988da,
    0x983e5152, 0xa831c66d, 0xb00327c8, 0xbf597fc7, 0xc6e00bf3, 0xd5a79147,
    0x06ca6351, 0x14292967, 0x27b70a85, 0x2e1b2138, 0x4d2c6dfc, 0x53380d13,
    0x650a7354, 0x766a0abb, 0x81c2c92e, 0x92722c85, 0xa2bfe8a1, 0xa81a664b,
    0xc24b8b70, 0xc76c51a3, 0xd192e819, 0xd6990624, 0xf40e3585, 0x106aa070,
    0x19a4c116, 0x1e376c08, 0x2748774c, 0x34b0bcb5, 0x391c0cb3, 0x4ed8aa4a,
    0x5b9cca4f, 0x682e6ff3, 0x748f82ee, 0x78a5636f, 0x84c87814, 0x8cc70208,
    0x90befffa, 0xa4506ceb, 0xbef9a3f7, 0xc67178f2,
};

inline uint32_t rotr(uint32_t x, int n) { return (x >> n) | (x << (32 - n)); }

void sha256Block(uint32_t h[8], const uint8_t* block) {
    uint32_t w[64];
    for (int i = 0; i < 16; ++i) {
        w[i] = (static_cast<uint32_t>(block[4 * i]) << 24) |
               (static_cast<uint32_t>(block[4 * i + 1]) << 16) |
               (static_cast<uint32_t>(block[4 * i + 2]) << 8) |
               static_cast<uint32_t>(block[4 * i + 3]);
    }
    for (int i = 16; i < 64; ++i) {
        const uint32_t s0 = rotr(w[i - 15], 7) ^ rotr(w[i - 15], 18) ^ (w[i - 15] >> 3);
        const uint32_t s1 = rotr(w[i - 2], 17) ^ rotr(w[i - 2], 19) ^ (w[i - 2] >> 10);
        w[i] = w[i - 16] + s0 + w[i - 7] + s1;
    }
    uint32_t a = h[0], b = h[1], c = h[2], d = h[3];
    uint32_t e = h[4], f = h[5], g = h[6], hh = h[7];
    for (int i = 0; i < 64; ++i) {
        const uint32_t s1 = rotr(e, 6) ^ rotr(e, 11) ^ rotr(e, 25);
        const uint32_t ch = (e & f) ^ (~e & g);
        const uint32_t t1 = hh + s1 + ch + kSha256K[i] + w[i];
        const uint32_t s0 = rotr(a, 2) ^ rotr(a, 13) ^ rotr(a, 22);
        const uint32_t maj = (a & b) ^ (a & c) ^ (b & c);
        const uint32_t t2 = s0 + maj;
        hh = g; g = f; f = e; e = d + t1;
        d = c; c = b; b = a; a = t1 + t2;
    }
    h[0] += a; h[1] += b; h[2] += c; h[3] += d;
    h[4] += e; h[5] += f; h[6] += g; h[7] += hh;
}

} // namespace

void sha256(const uint8_t* data, size_t len, uint8_t out[32]) {
    uint32_t h[8] = {0x6a09e667, 0xbb67ae85, 0x3c6ef372, 0xa54ff53a,
                     0x510e527f, 0x9b05688c, 0x1f83d9ab, 0x5be0cd19};
    size_t off = 0;
    for (; off + 64 <= len; off += 64) sha256Block(h, data + off);
    uint8_t tail[128] = {};
    const size_t rem = len - off;
    if (rem > 0) std::memcpy(tail, data + off, rem);
    tail[rem] = 0x80;
    const size_t total = (rem + 9 <= 64) ? 64 : 128;
    const uint64_t bits = static_cast<uint64_t>(len) * 8u;
    for (int i = 0; i < 8; ++i) {
        tail[total - 1 - static_cast<size_t>(i)] =
            static_cast<uint8_t>(bits >> (8 * i));
    }
    sha256Block(h, tail);
    if (total == 128) sha256Block(h, tail + 64);
    for (int i = 0; i < 8; ++i) {
        out[4 * i] = static_cast<uint8_t>(h[i] >> 24);
        out[4 * i + 1] = static_cast<uint8_t>(h[i] >> 16);
        out[4 * i + 2] = static_cast<uint8_t>(h[i] >> 8);
        out[4 * i + 3] = static_cast<uint8_t>(h[i]);
    }
}

// --- Framer -----------------------------------------------------------------

int FrameDecoder::packetLength(int id) {
    switch (id) {
        case kPktPtu:  return 14;
        case kPktGps:  return 18;
        case kPktEptu: return 20;
        case kPktEgps: return 30;
        default:       return 0;
    }
}

uint16_t FrameDecoder::crc16(const uint8_t* bytes, size_t len) {
    uint32_t rem = 0x1D0F;
    for (size_t i = 0; i < len; ++i) {
        rem ^= static_cast<uint32_t>(bytes[i]) << 8;
        for (int b = 0; b < 8; ++b) {
            rem = (rem & 0x8000u) ? ((rem << 1) ^ 0x1021u) : (rem << 1);
        }
        rem &= 0xFFFFu;
    }
    return static_cast<uint16_t>(rem);
}

void FrameDecoder::pushByte(int b, FrameSink& sink) {
    if (len_ == static_cast<int>(sizeof(buf_))) {
        // Pathological non-packet data filled the buffer; slip one byte.
        std::memmove(buf_, buf_ + 1, static_cast<size_t>(len_ - 1));
        --len_;
    }
    buf_[len_++] = static_cast<uint8_t>(b & 0xFF);
    hunt(sink);
}

void FrameDecoder::hunt(FrameSink& sink) {
    int start = 0;
    while (len_ - start >= 2) {
        if (buf_[start] != kSoh) { ++start; continue; }
        const int id = buf_[start + 1];
        int pkt_len;
        if (id == kPktXdata) {
            if (len_ - start < 3) break;            // need the length byte
            pkt_len = 3 + buf_[start + 2] + 2;
        } else {
            pkt_len = packetLength(id);
            if (pkt_len == 0) { ++start; continue; } // not a known id
        }
        if (len_ - start < pkt_len) break;          // wait for more bytes

        const uint8_t* p = buf_ + start;
        const uint16_t calc = crc16(p, static_cast<size_t>(pkt_len - 2));
        const uint16_t wire = static_cast<uint16_t>(
            (p[pkt_len - 2] << 8) | p[pkt_len - 1]);
        if (calc == wire) {
            ++packets_ok_;
            sink.onImetFrameResult(true);
            if (id == kPktGps || id == kPktEgps) {
                parseGps(p, id == kPktEgps, static_cast<size_t>(pkt_len), sink);
            } else if (id == kPktPtu || id == kPktEptu) {
                parsePtu(p, sink);
            }
            // XDATA (auxiliary sensor payload): CRC-verified, not decoded.
            start += pkt_len;
        } else {
            ++crc_failures_;
            sink.onImetFrameResult(false);
            ++start;                                // slip one byte, realign
        }
    }
    if (start > 0) {
        std::memmove(buf_, buf_ + start, static_cast<size_t>(len_ - start));
        len_ -= start;
    }
}

void FrameDecoder::parseGps(const uint8_t* p, bool extended, size_t len,
                            FrameSink& sink) {
    const double lat = leFloat(p + 2);
    const double lon = leFloat(p + 6);
    if (!std::isfinite(lat) || !std::isfinite(lon)) return;
    if (lat < -90.0 || lat > 90.0 || lon < -180.0 || lon > 180.0) return;

    Gps gps;
    gps.latitude_deg = lat;
    gps.longitude_deg = lon;
    // 16-bit altitude biased +5000 m so stations below sea level still
    // encode as unsigned.
    gps.altitude_meters = static_cast<double>(((p[11] << 8) | p[10]) - 5000);
    gps.num_sats = p[12];
    const uint8_t* time_at = p + (extended ? 25 : 13);
    gps.hour = time_at[0];
    gps.minute = time_at[1];
    gps.second = time_at[2];
    if (extended) {
        const double v_e = leFloat(p + 13);
        const double v_n = leFloat(p + 17);
        const double v_u = leFloat(p + 21);
        if (std::isfinite(v_e) && std::isfinite(v_n)) {
            gps.speed_mps = std::hypot(v_e, v_n);
            double hdg = std::atan2(v_e, v_n) * 180.0 / kPi;
            if (hdg < 0.0) hdg += 360.0;
            if (hdg >= 360.0) hdg -= 360.0;
            gps.heading_deg = hdg;
        }
        if (std::isfinite(v_u)) gps.climb_mps = v_u;
    }
    sink.onImetGps(gps, p, len);
}

void FrameDecoder::parsePtu(const uint8_t* p, FrameSink& sink) {
    Ptu ptu;
    ptu.packet_number = (p[3] << 8) | p[2];
    ptu.pressure_hpa = (p[4] | (p[5] << 8) | (p[6] << 16)) / 100.0;
    // Signed 16-bit little-endian centidegrees. The capture that first
    // validated the Kotlin decoder sends exactly -273.15 C when it has no
    // usable temperature (and a constant 344.54 % humidity): neither can be
    // atmospheric data, so both are reported as absent.
    const int t_raw = static_cast<int16_t>(p[7] | (p[8] << 8));
    const double t = t_raw / 100.0;
    ptu.temperature_c = (t > -273.15) ? t : std::numeric_limits<double>::quiet_NaN();
    const double u = (p[9] | (p[10] << 8)) / 100.0;
    ptu.humidity_pct = (u >= 0.0 && u <= 100.0)
                           ? u
                           : std::numeric_limits<double>::quiet_NaN();
    ptu.battery_v = p[11] / 10.0;
    sink.onImetPtu(ptu);
}

// --- Identity ---------------------------------------------------------------

double roundFrequencyMhz(double frequencyMhz) {
    return rintHalfEven(frequencyMhz * 10.0) / 10.0;
}

std::string identifier(int64_t powerOnEpochSeconds, double frequencyMhz) {
    const int64_t days = floorDiv(powerOnEpochSeconds, 86400);
    const int64_t sod = powerOnEpochSeconds - days * 86400;
    int y, m, d;
    civilFromDays(days, y, m, d);

    // "%.3f" of a frequency already quantised to 100 kHz is exactly k * 100
    // thousandths for the integer k = rint(value * 10).
    const double quantised = roundFrequencyMhz(frequencyMhz);
    const long long milli =
        static_cast<long long>(rintHalfEven(quantised * 10.0)) * 100;
    const long long magnitude = milli < 0 ? -milli : milli;

    char text[96];
    const int n = std::snprintf(
        text, sizeof(text), "%04d-%02d-%02dT%02d:%02d:%02dZ%s%lld.%03lld MHzSONDE",
        y, m, d, static_cast<int>(sod / 3600), static_cast<int>((sod / 60) % 60),
        static_cast<int>(sod % 60), milli < 0 ? "-" : "", magnitude / 1000,
        magnitude % 1000);
    if (n <= 0 || n >= static_cast<int>(sizeof(text))) return {};

    uint8_t digest[32];
    sha256(reinterpret_cast<const uint8_t*>(text), static_cast<size_t>(n), digest);
    static const char kHex[] = "0123456789ABCDEF";
    std::string id = "IMET-";
    for (int i = 28; i < 32; ++i) {
        id.push_back(kHex[digest[i] >> 4]);
        id.push_back(kHex[digest[i] & 0x0F]);
    }
    return id;
}

bool frameEpochSeconds(int hour, int minute, int second,
                       int64_t receiverEpochMillis, int64_t& epochSeconds) {
    if (hour < 0 || hour > 23 || minute < 0 || minute > 59 || second < 0 ||
        second > 59) {
        return false;
    }
    int64_t days = floorDiv(receiverEpochMillis, 86400000);
    const int64_t ms_of_day = receiverEpochMillis - days * 86400000;
    const int receiver_hour = static_cast<int>(ms_of_day / 3600000);
    if (receiver_hour == 0 && hour == 23) --days;
    if (receiver_hour == 23 && hour == 0) ++days;
    epochSeconds = days * 86400 + hour * 3600 + minute * 60 + second;
    return true;
}

void IdentityTracker::onPtu(int packetNumber) {
    constexpr int kWrapHigh = 32768;
    constexpr int kWrapLow = 32767;
    constexpr int64_t kCounterModulus = 65536;
    const int next = packetNumber;
    if (have_counter_) {
        const int previous = last_raw_counter_;
        if (previous >= kWrapHigh && next <= kWrapLow) {
            if (latched_id_.empty()) {
                // No established power-on identity: nothing says this is a
                // wrap rather than a new session. Fail safe to the raw low
                // counter and relearn the cadence.
                counter_epoch_offset_ = 0;
                provisional_counter_wrap_ = false;
                resetCadenceInference();
                candidates_.clear();
            } else {
                counter_epoch_offset_ += kCounterModulus;
                provisional_counter_wrap_ = true;
                replacement_quarantined_ = true;
            }
        } else if (previous > next) {
            // A counter restart can be a power cycle or a new sonde on the
            // same frequency. Relearn the rate; keep the old latch, in
            // quarantine, until replacement consensus or until the original
            // sequence resumes with its exact established candidate.
            counter_epoch_offset_ = 0;
            provisional_counter_wrap_ = false;
            resetCadenceInference();
            candidates_.clear();
            replacement_candidates_.clear();
            replacement_quarantined_ = !latched_id_.empty();
            counter_restart_quarantined_ = !latched_id_.empty();
        }
    }
    have_counter_ = true;
    last_raw_counter_ = next;
}

IdentityResult IdentityTracker::onGps(int numSats, int hour, int minute,
                                      int second, int64_t receiverEpochMillis) {
    IdentityResult result;
    std::string serial =
        resolveIdentity(numSats, hour, minute, second, receiverEpochMillis);
    if (serial.empty()) return result;
    // Every identity resolveIdentity returns is the current latch: bind it to
    // the model that latch was established under, never to a provisional
    // cadence vote being relearned.
    if (latched_type_ == Type::None) return result;
    result.serial = std::move(serial);
    result.model = (latched_type_ == Type::IMet1) ? Model::IMet1 : Model::IMet4;
    return result;
}

IdentityResult IdentityTracker::current() const {
    IdentityResult result;
    std::string serial = latchedUnlessQuarantined();
    if (serial.empty() || latched_type_ == Type::None) return result;
    result.serial = std::move(serial);
    result.model = (latched_type_ == Type::IMet1) ? Model::IMet1 : Model::IMet4;
    return result;
}

std::string IdentityTracker::resolveIdentity(int numSats, int hour, int minute,
                                             int second,
                                             int64_t receiverEpochMillis) {
    // An established identity survives a later frame with too few satellites
    // or malformed time fields; valid frames continue below so a real new
    // same-frequency session can still be detected.
    if (numSats < kMinSats) return latchedUnlessQuarantined();
    int64_t epoch = 0;
    if (!frameEpochSeconds(hour, minute, second, receiverEpochMillis, epoch)) {
        return latchedUnlessQuarantined();
    }
    if (!have_counter_) return latchedUnlessQuarantined();
    const int64_t counter =
        static_cast<int64_t>(last_raw_counter_) + counter_epoch_offset_;

    const Type cadence = observeCadence(epoch, counter);
    const Type established_type = type_;
    Type active_type = established_type;
    if (established_type == Type::None) {
        if (cadence != Type::None) recordTypeVote(cadence);
        active_type = (type_ != Type::None)
                          ? type_
                          : (type_votes_.empty() ? Type::None : type_votes_.back());
        if (active_type == Type::None) return latchedUnlessQuarantined();
    } else if (cadence != Type::None && cadence != established_type) {
        // Stop publication on the first contradictory model observation.
        cadence_quarantined_ = true;
        replacement_quarantined_ = true;
        recordTypeVote(cadence);
        if (type_ == established_type) return {};
        // A second exact opposite-rate pair changed the model. The new
        // identity must still earn the stronger replacement vote.
        cadence_quarantined_ = false;
        counter_restart_quarantined_ = true;
        replacement_candidates_.clear();
        active_type = type_;
    } else if (cadence == established_type && cadence_quarantined_) {
        // One contradictory pair was packet phasing, not a new model.
        cadence_quarantined_ = false;
        type_votes_.clear();
    }

    // After a contradiction only an exact established-model vote (above) may
    // clear the quarantine; an unclassifiable follow-up pair must not resume
    // publication because its provisional candidate matches the old latch.
    if (cadence_quarantined_) return {};

    const Type candidate_type = active_type;
    if (candidate_type == Type::None) return {};
    const int64_t elapsed =
        (candidate_type == Type::IMet1) ? counter / 2 : counter;
    Candidate candidate;
    candidate.power_on = epoch - elapsed;
    candidate.id = identifier(candidate.power_on, frequency_mhz_);

    const auto votesFor = [&candidate](const std::vector<Candidate>& v) {
        return static_cast<int>(std::count_if(
            v.begin(), v.end(),
            [&candidate](const Candidate& c) { return c.id == candidate.id; }));
    };

    if (!latched_id_.empty()) {
        const std::string established = latched_id_;
        const int64_t diff = candidate.power_on - latched_power_on_;
        const int64_t separation = diff < 0 ? -diff : diff;
        const bool matches_model = candidate_type == latched_type_;
        if (provisional_counter_wrap_) {
            if (matches_model && (candidate.id == established ||
                                  separation <= kPairingJitterSeconds)) {
                provisional_counter_wrap_ = false;
                replacement_candidates_.clear();
                replacement_quarantined_ = false;
                counter_restart_quarantined_ = false;
                return established;
            }
            // The high-to-low transition was a new or power-cycled sonde,
            // not a wrap: drop the provisional +65536 and relearn the rate
            // from the unextended counter. No transition frame keeps the old
            // serial.
            counter_epoch_offset_ = 0;
            provisional_counter_wrap_ = false;
            resetCadenceInference();
            candidates_.clear();
            replacement_candidates_.clear();
            replacement_quarantined_ = true;
            counter_restart_quarantined_ = true;
            return {};
        }
        if (matches_model &&
            (candidate.id == established ||
             (!counter_restart_quarantined_ &&
              separation < kMinNewSessionSeparationSeconds))) {
            replacement_candidates_.clear();
            replacement_quarantined_ = false;
            counter_restart_quarantined_ = false;
            return established;
        }

        replacement_quarantined_ = true;
        replacement_candidates_.push_back(candidate);
        if (static_cast<int>(replacement_candidates_.size()) >
            kReplacementConsensusWindow) {
            replacement_candidates_.erase(replacement_candidates_.begin());
        }
        // A provisional one-vote cadence may build candidates, but it never
        // rotates identity / model by itself.
        if (votesFor(replacement_candidates_) < kReplacementConsensusVotes ||
            type_ != candidate_type) {
            return {};
        }
        latched_id_ = candidate.id;
        latched_type_ = candidate_type;
        latched_power_on_ = candidate.power_on;
        replacement_candidates_.clear();
        candidates_.clear();
        replacement_quarantined_ = false;
        counter_restart_quarantined_ = false;
        return candidate.id;
    }

    provisional_counter_wrap_ = false;
    candidates_.push_back(candidate);
    if (static_cast<int>(candidates_.size()) > kConsensusWindow) {
        candidates_.erase(candidates_.begin());
    }
    // Candidates accumulate from the first cadence vote, but publication
    // needs the concrete two-vote model decision as well.
    if (votesFor(candidates_) < kConsensusVotes || type_ != candidate_type) {
        return {};
    }
    latched_id_ = candidate.id;
    latched_type_ = candidate_type;
    latched_power_on_ = candidate.power_on;
    return candidate.id;
}

// Observe one consecutive cadence pair; the reference always advances.
IdentityTracker::Type IdentityTracker::observeCadence(int64_t epoch,
                                                      int64_t counter) {
    const bool had = have_cadence_;
    const int64_t previous_epoch = cadence_epoch_;
    const int64_t previous_counter = cadence_counter_;
    have_cadence_ = true;
    cadence_epoch_ = epoch;
    cadence_counter_ = counter;
    if (!had) return Type::None;
    const int64_t dt = epoch - previous_epoch;
    const int64_t dc = counter - previous_counter;
    if (dt <= 0 || dc <= 0) return Type::None;
    if (dc == dt) return Type::IMet4;
    if (dc == 2 * dt) return Type::IMet1;
    return Type::None;
}

void IdentityTracker::recordTypeVote(Type vote) {
    if (!type_votes_.empty() && type_votes_.back() != vote) {
        type_votes_.clear();
        candidates_.clear();
        replacement_candidates_.clear();
    }
    type_votes_.push_back(vote);
    if (static_cast<int>(type_votes_.size()) > kTypeConsensusWindow) {
        type_votes_.erase(type_votes_.begin());
    }
    if (std::count(type_votes_.begin(), type_votes_.end(), vote) >=
        kTypeConsensusVotes) {
        type_ = vote;
        type_votes_.clear();
    }
}

void IdentityTracker::resetCadenceInference() {
    type_ = Type::None;
    have_cadence_ = false;
    cadence_epoch_ = 0;
    cadence_counter_ = 0;
    type_votes_.clear();
    cadence_quarantined_ = false;
}

} // namespace imet
} // namespace sonde
