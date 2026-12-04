// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 Clive Blackledge
//
// decoder_quality_bench: false-decode and retention oracle for the DFM and
// RS41 decoders. Build it against both numeric profiles (the reference tree
// also builds decoder_quality_bench_embedded against sonde_embedded) and
// compare. Every scene is deterministic (fixed seeds, splitmix64).
//
//   decoder_quality_bench dfm  <rate> <push> <cn_lo> <cn_hi> <seeds> <seconds> [frames]
//   decoder_quality_bench rs41 <rate> <push> <cn_lo> <cn_hi> <seeds> <seconds> [demod_hz]
//   decoder_quality_bench noise <rate> <seconds> <seeds>
//
// DFM scene: a moving DFM17 with the CONF rotation measured on the real
// captures ([0,1,2,X], X = 3..A, idle 9, serial halves on 0xA alternating
// per visit: one full serial every 64 frames, ~14 s) and a nine-channel DAT
// cycle (status, UTC ms, lat, lon, alt, 3 x PTU, date) whose values change
// every cycle. Env DQB_CONF=stress sends a serial half in 2 of 3 frames
// instead; env DQB_BT sets the Gaussian BT. Gaussian-filtered 2FSK (BT 1.0, +/-2.4 kHz), 2500 chips/s at
// +30 ppm, complex AWGN for C/N in 10 kHz, the composite held at a fixed RMS
// (ADC loading; CU8 round trip above 100 kS/s, the embedded integer CIC's
// input contract). C/N steps run cn_lo..cn_hi in 1 dB steps.
//
// Every emitted record is checked against what was TRANSMITTED (exact sets
// of serials / coordinates / timestamps), and the frame that produced it is
// identified by Hamming distance so per-codeword miscorrections are known:
//   bad_ser       record carries a serial that was never sent
//   bad_ser_conf  ... with serial_confirmed = 1 (would pass the uploader)
//   bad_pos       lat / lon / alt never sent
//   bad_time      timestamp never sent
//   torn          epoch-complete record whose position is not the fix of
//                 its own timestamp
//   upload        crc_ok + confirmed serial + epoch-complete + timestamp
//                 (SondeHubClient.telemetryUploadIssue's decoder-side gates)
//   upload_bad    upload records with any of the faults above (the number
//                 that pollutes a public archive)
//   gross_pos / gross_time / upload_gross: the same restricted to errors of
//                 > 100 m horizontal, > 50 m vertical or >= 2 s (smaller
//                 errors are low-nibble miscorrections, GPS-noise sized)
// With [frames] = "frames" one line per emitted frame is printed (block
// corrections, miscorrected codewords, CONF channel) for gate studies.

#include "dfm_quality_scene.h"
#include "numeric_profile.h"
#include "pipeline.h"
#include "rs41_protocol.h"
#include "rs41_scene.h"

#include <algorithm>
#include <array>
#include <cinttypes>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <iterator>
#include <limits>
#include <map>
#include <set>
#include <string>
#include <vector>

using namespace sonde;
using namespace sonde::test;

namespace {

template <class T>
T nearestDist(const std::set<T>& s, T v) {
    if (s.empty()) return std::numeric_limits<T>::max();
    auto it = s.lower_bound(v);
    T best = std::numeric_limits<T>::max();
    if (it != s.end()) best = *it - v;
    if (it != s.begin()) best = std::min(best, T(v - *std::prev(it)));
    return best;
}

struct DfmStats {
    int tx = 0, frames = 0, distinct = 0, dup = 0;
    int mis_frames = 0;               // frames with any miscorrected codeword
    int bad_ser = 0, bad_ser_conf = 0, bad_pos = 0, bad_time = 0, torn = 0;
    int upload = 0, upload_bad = 0;
    int gross_pos = 0, gross_time = 0, upload_gross = 0;
    int ser_records = 0, conf_records = 0; // records with the right (confirmed) serial
    double first_ser_s = 0, first_conf_s = 0;
    int first_ser_n = 0, first_conf_n = 0, never_conf = 0;
    void add(const DfmStats& o) {
        tx += o.tx; frames += o.frames; distinct += o.distinct; dup += o.dup;
        mis_frames += o.mis_frames; bad_ser += o.bad_ser; bad_ser_conf += o.bad_ser_conf;
        bad_pos += o.bad_pos; bad_time += o.bad_time; torn += o.torn; upload += o.upload;
        upload_bad += o.upload_bad; gross_pos += o.gross_pos; gross_time += o.gross_time;
        upload_gross += o.upload_gross; ser_records += o.ser_records; conf_records += o.conf_records;
        first_ser_s += o.first_ser_s; first_conf_s += o.first_conf_s;
        first_ser_n += o.first_ser_n; first_conf_n += o.first_conf_n; never_conf += o.never_conf;
    }
};

DfmStats runDfmScene(const DfmTruth& t, double rate, size_t push, double cn, uint64_t seed,
                     bool dumpFrames, bool noiseOnly = false) {
    // Wide input (>= 0.9 MS/s, the Tab5 Track path): the sonde sits 300 kHz
    // off the tuner centre and the pipeline channelizes it; otherwise it is
    // near the centre (Tab5 lock path after the frontend pre-decimator). The
    // sonde is 1.5 kHz off the listen frequency in both cases.
    const double tuneOff = rate >= 900000.0 ? 300000.0 : 0.0;
    const DfmScene sc = makeDfmScene(t, rate, tuneOff + 1500.0, cn, seed, noiseOnly);
    DfmStats st;
    st.tx = noiseOnly ? 0 : static_cast<int>(t.frames.size());
    std::vector<int> seen(t.frames.size(), 0);
    Pipeline pipe;
    pipe.setCenterFrequency(403.0e6 + tuneOff);
    pipe.setChannelBandwidthHz(12000.0);
    size_t pos = 0;
    bool haveSer = false, haveConf = false;
    const double frameSamples = 560.0 * sc.spc;
    pipe.setTelemetryCallback([&](const Telemetry& r) {
        if (!r.crc_ok) return;
        ++st.frames;
        const FrameAudit a = auditFrame(t, r.raw_frame_hex);
        if (a.tx >= 0 && a.dist <= 40) {
            if (seen[static_cast<size_t>(a.tx)]++ == 0) ++st.distinct;
            else ++st.dup;
        }
        const bool mis = a.mis[0] + a.mis[1] + a.mis[2] > 0;
        if (mis) ++st.mis_frames;
        const bool badSer = !r.serial.empty() && r.serial != kDfmSerialStr;
        const int32_t lat = int32_t(std::llround(r.latitude_deg * 1e7));
        const int32_t lon = int32_t(std::llround(r.longitude_deg * 1e7));
        const int32_t alt = int32_t(std::llround(r.altitude_meters * 100.0));
        const bool badPos = !t.lat.count(lat) || !t.lon.count(lon) ||
                            (r.altitude_meters != 0.0 && !t.alt.count(alt));
        const bool badTime = r.timestamp_utc_ms > 0 && !t.ts.count(r.timestamp_utc_ms);
        bool torn = false;
        if (r.position_epoch_complete && r.timestamp_utc_ms > 0) {
            const auto it = t.fix.find(r.timestamp_utc_ms);
            torn = it == t.fix.end() || it->second[0] != lat || it->second[1] != lon ||
                   it->second[2] != alt;
        }
        const bool upload = !r.serial.empty() && r.serial_confirmed &&
                            r.position_epoch_complete && r.timestamp_utc_ms > 0;
        // Gross errors: farther than any transmitted value by > 100 m
        // horizontally (1e-7 deg ~ 0.0111 m), > 50 m vertically, or a
        // timestamp >= 2 s from every transmitted one.
        // An epoch-complete record claims the fix OF ITS TIMESTAMP: measure
        // against that fix; any other record against the nearest value sent.
        double dLatM = double(nearestDist(t.lat, lat)) * 0.0111;
        double dLonM = double(nearestDist(t.lon, lon)) * 0.0111 * 0.667;
        double dAltM = r.altitude_meters != 0.0 ? double(nearestDist(t.alt, alt)) * 0.01 : 0.0;
        if (r.position_epoch_complete) {
            const auto it = t.fix.find(r.timestamp_utc_ms);
            if (it != t.fix.end()) {
                dLatM = std::fabs(double(lat - it->second[0])) * 0.0111;
                dLonM = std::fabs(double(lon - it->second[1])) * 0.0111 * 0.667;
                dAltM = std::fabs(double(alt - it->second[2])) * 0.01;
            }
        }
        const int64_t dTs = r.timestamp_utc_ms > 0 ? nearestDist(t.ts, int64_t(r.timestamp_utc_ms)) : 0;
        const bool grossPos = dLatM > 100.0 || dLonM > 100.0 || dAltM > 50.0;
        const bool grossTime = dTs >= 2000;
        st.gross_pos += grossPos;
        st.gross_time += grossTime;
        st.upload_gross += upload && (badSer || grossPos || grossTime);
        st.bad_ser += badSer;
        st.bad_ser_conf += badSer && r.serial_confirmed;
        st.bad_pos += badPos;
        st.bad_time += badTime;
        st.torn += torn;
        st.upload += upload;
        st.upload_bad += upload && (badSer || badPos || badTime || torn);
        const double tsec = (static_cast<double>(pos) - static_cast<double>(sc.lead)) / rate;
        if (!badSer && !r.serial.empty()) {
            ++st.ser_records;
            if (!haveSer) {
                haveSer = true;
                st.first_ser_s = tsec;
                st.first_ser_n = 1;
            }
            if (r.serial_confirmed) {
                ++st.conf_records;
                if (!haveConf) {
                    haveConf = true;
                    st.first_conf_s = tsec;
                    st.first_conf_n = 1;
                }
            }
        }
        if (dumpFrames) {
            std::printf("F cn=%.1f seed=%" PRIu64 " tx=%d dist=%d corr=%d,%d,%d mis=%d,%d,%d "
                        "mask=%x,%x,%x conf=%X dat=%X,%X ser=%s sc=%d epoch=%d bad=%d%d%d%d up=%d "
                        "err=%.0f,%.0f,%.0f,%" PRId64 "\n",
                        cn, seed, a.tx, a.dist, a.corr[0], a.corr[1], a.corr[2], a.mis[0],
                        a.mis[1], a.mis[2], a.misMask[0], a.misMask[1], a.misMask[2], a.confCh,
                        a.datCh[0], a.datCh[1], r.serial.empty() ? "-" : r.serial.c_str(),
                        r.serial_confirmed ? 1 : 0, r.position_epoch_complete ? 1 : 0,
                        badSer, badPos, badTime, torn, upload, dLatM, dLonM, dAltM, dTs);
        }
    });
    (void)frameSamples;
    for (size_t off = 0; off < sc.iq.size(); off += push) {
        const size_t k = std::min(push, sc.iq.size() - off);
        pos = off + k;
        pipe.pushIQFloat(sc.iq.data() + off, k, rate, 403.0e6);
    }
    if (!haveConf && !noiseOnly) st.never_conf = 1;
    return st;
}

void printDfm(const char* tag, double cn, const DfmStats& s) {
    std::printf("%s cn10k=%5.1f tx=%d frames=%d distinct=%d dup=%d mis_frames=%d "
                "bad_ser=%d bad_ser_conf=%d bad_pos=%d bad_time=%d torn=%d upload=%d "
                "upload_bad=%d gross_pos=%d gross_time=%d upload_gross=%d ser_rec=%d conf_rec=%d "
                "t_ser=%.1f t_conf=%.1f never_conf=%d\n",
                tag, cn, s.tx, s.frames, s.distinct, s.dup, s.mis_frames, s.bad_ser,
                s.bad_ser_conf, s.bad_pos, s.bad_time, s.torn, s.upload, s.upload_bad,
                s.gross_pos, s.gross_time, s.upload_gross,
                s.ser_records, s.conf_records,
                s.first_ser_n ? s.first_ser_s / s.first_ser_n : -1.0,
                s.first_conf_n ? s.first_conf_s / s.first_conf_n : -1.0, s.never_conf);
}

int runDfm(double rate, size_t push, double cnLo, double cnHi, int seeds, double seconds,
           bool dumpFrames) {
    const int frames = static_cast<int>(seconds / 0.224);
    const DfmTruth t = makeDfmTruth(frames);
    std::printf("dfm rate=%.0f push=%zu seeds=%d frames_per_seed=%d profile=%s\n", rate, push,
                seeds, frames, SONDE_EMBEDDED ? "embedded" : "reference");
    DfmStats all;
    for (double cn = cnLo; cn <= cnHi + 1e-9; cn += 1.0) {
        DfmStats step;
        for (int s = 1; s <= seeds; ++s) {
            step.add(runDfmScene(t, rate, push, cn, static_cast<uint64_t>(s) + 1000u * static_cast<uint64_t>(cn + 50.0), dumpFrames));
        }
        printDfm("step", cn, step);
        all.add(step);
    }
    printDfm("total", 0.0, all);
    return 0;
}

// ---------------------------------------------------------------------------
// RS41
// ---------------------------------------------------------------------------

struct Rs41Stats {
    int tx = 0, frames = 0, exact = 0, bad_ser = 0, bad_ser_conf = 0, unconf = 0;
    int bad_pos = 0, upload = 0, upload_bad = 0;
    void add(const Rs41Stats& o) {
        tx += o.tx; frames += o.frames; exact += o.exact; bad_ser += o.bad_ser;
        bad_ser_conf += o.bad_ser_conf; unconf += o.unconf; bad_pos += o.bad_pos;
        upload += o.upload; upload_bad += o.upload_bad;
    }
};

Rs41Stats runRs41Scene(double rate, size_t push, double cn, uint64_t seed, double seconds,
                       double demodHz, bool noiseOnly) {
    SceneParams p;
    p.rate = rate;
    p.offset_hz = rate >= 900000.0 ? 300000.0 : rate >= 200000.0 ? 50000.0 : 0.0;
    p.cn_db = cn;
    p.signal = !noiseOnly;
    p.seconds = seconds;
    p.seed = seed;
    p.serial = "S1234567";
    Rs41Scene scene(p);
    Rs41Stats st;
    st.tx = static_cast<int>(scene.frames().size());
    Pipeline pipe;
    const double center = 403.0e6;
    pipe.setCenterFrequency(center + p.offset_hz);
    pipe.setChannelBandwidthHz(25000.0);
    if (demodHz > 0) pipe.setDemodRateHz(demodHz);
    pipe.setTelemetryCallback([&](const Telemetry& r) {
        if (!r.crc_ok) return;
        ++st.frames;
        const bool badSer = r.serial != "S1234567";
        st.bad_ser += badSer;
        st.bad_ser_conf += badSer && r.serial_confirmed;
        st.unconf += !r.serial_confirmed;
        // Frame k: counter 1000 + k, lat 50 + 0.001 k, lon 8 + 0.0015 k.
        const int k = static_cast<int>(r.frame_counter) - 1000;
        bool badPos = false;
        if (r.position_epoch_complete) {
            badPos = std::fabs(r.latitude_deg - (50.0 + 0.001 * k)) > 1e-6 ||
                     std::fabs(r.longitude_deg - (8.0 + 0.0015 * k)) > 1e-6;
        }
        st.bad_pos += badPos;
        const bool up = r.serial_confirmed && r.position_epoch_complete && !r.serial.empty();
        st.upload += up;
        st.upload_bad += up && (badSer || badPos);
        if (!badSer && !badPos && r.position_epoch_complete) ++st.exact;
        if (badSer) {
            std::printf("R41BAD cn=%.1f seed=%" PRIu64 " serial=%s conf=%d fc=%u pec=%d\n", cn,
                        seed, r.serial.c_str(), r.serial_confirmed ? 1 : 0, r.frame_counter,
                        r.position_epoch_complete ? 1 : 0);
        }
    });
    std::vector<float> buf(2 * push);
    while (scene.produced() < scene.total()) {
        const size_t k = scene.fill(buf.data(), push);
        pipe.pushIQFloat(reinterpret_cast<const Complex*>(buf.data()), k, rate, center);
    }
    return st;
}

int runRs41(double rate, size_t push, double cnLo, double cnHi, int seeds, double seconds,
            double demodHz) {
    std::printf("rs41 rate=%.0f push=%zu seeds=%d seconds=%.0f demod=%.0f profile=%s\n", rate,
                push, seeds, seconds, demodHz, SONDE_EMBEDDED ? "embedded" : "reference");
    Rs41Stats all;
    for (double cn = cnLo; cn <= cnHi + 1e-9; cn += 1.0) {
        Rs41Stats s;
        for (int i = 1; i <= seeds; ++i) {
            s.add(runRs41Scene(rate, push, cn, static_cast<uint64_t>(i) + 977u * static_cast<uint64_t>(cn + 50.0), seconds, demodHz, false));
        }
        std::printf("step cn=%5.1f tx=%d frames=%d exact_pec=%d bad_ser=%d bad_ser_conf=%d "
                    "unconfirmed=%d bad_pos=%d upload=%d upload_bad=%d\n",
                    cn, s.tx, s.frames, s.exact, s.bad_ser, s.bad_ser_conf, s.unconf, s.bad_pos,
                    s.upload, s.upload_bad);
        all.add(s);
    }
    std::printf("total tx=%d frames=%d exact_pec=%d bad_ser=%d bad_ser_conf=%d unconfirmed=%d "
                "bad_pos=%d upload=%d upload_bad=%d\n",
                all.tx, all.frames, all.exact, all.bad_ser, all.bad_ser_conf, all.unconf,
                all.bad_pos, all.upload, all.upload_bad);
    return 0;
}

int runNoise(double rate, double seconds, int seeds) {
    const int frames = static_cast<int>(seconds / 0.224);
    const DfmTruth t = makeDfmTruth(frames);
    DfmStats dfm;
    Rs41Stats rs;
    for (int s = 1; s <= seeds; ++s) {
        dfm.add(runDfmScene(t, rate, 16384, 0.0, 5000u + static_cast<uint64_t>(s), false, true));
        rs.add(runRs41Scene(rate, 16384, 0.0, 6000u + static_cast<uint64_t>(s), seconds, 0.0, true));
    }
    std::printf("noise rate=%.0f seconds=%.0f seeds=%d profile=%s dfm_frames=%d dfm_bad_ser=%d "
                "rs41_frames=%d rs41_bad_ser=%d\n",
                rate, seconds, seeds, SONDE_EMBEDDED ? "embedded" : "reference", dfm.frames,
                dfm.bad_ser, rs.frames, rs.bad_ser);
    return 0;
}

} // namespace

int main(int argc, char** argv) {
    const std::string mode = argc > 1 ? argv[1] : "";
    auto num = [&](int i, double d) { return argc > i ? std::atof(argv[i]) : d; };
    if (mode == "dfm") {
        return runDfm(num(2, 48000), static_cast<size_t>(num(3, 4096)), num(4, -2), num(5, 8),
                      static_cast<int>(num(6, 8)), num(7, 60),
                      argc > 8 && std::string(argv[8]) == "frames");
    }
    if (mode == "rs41") {
        return runRs41(num(2, 960000), static_cast<size_t>(num(3, 16384)), num(4, 5), num(5, 12),
                       static_cast<int>(num(6, 4)), num(7, 30), num(8, 0));
    }
    if (mode == "noise") {
        return runNoise(num(2, 48000), num(3, 60), static_cast<int>(num(4, 4)));
    }
    std::fprintf(stderr,
                 "usage: decoder_quality_bench dfm rate push cn_lo cn_hi seeds seconds [frames]\n"
                 "       decoder_quality_bench rs41 rate push cn_lo cn_hi seeds seconds [demod_hz]\n"
                 "       decoder_quality_bench noise rate seconds seeds\n");
    return 2;
}
