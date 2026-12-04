// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 Clive Blackledge
//
// The additive packet-radio input sonde_push_radio_symbols (a CC1101 packet
// capture: the FIFO delivers each received byte MSB first, i.e. transmission
// order), exercised with the repository's own RS41/DFM frame builders
// (tests/rs41_frame_builder.h, tests/dfm_quality_scene.h). Runs in both
// numeric profiles; the sample paths are not touched by this API.
//
// What it pins: an RS41 frame and a DFM frame sequence pushed as symbols in
// either FSK sense decode to the same telemetry as their known content; RS
// repairs injected bit errors; noise after a standard frame does not make it
// an extended one; the decoder gates and the retune rule apply; bad input is
// refused; a worker-thread context behaves like a synchronous one.

#include "test_harness.h"
#include "dfm_quality_scene.h"
#include "rs41_frame_builder.h"

#include <sonde.h>

#include <cmath>
#include <cstring>
#include <string>
#include <vector>

using namespace sonde::test;

namespace {

struct Got {
    int telemetry = 0;
    int crc_ok = 0;
    sonde_telemetry last{};
    std::vector<sonde_telemetry> all;
};

void onEvent(const sonde_event* e, void* user) {
    if (e->type != SONDE_EVENT_TELEMETRY || !e->telemetry) return;
    auto* g = static_cast<Got*>(user);
    ++g->telemetry;
    if (e->telemetry->crc_ok) ++g->crc_ok;
    g->last = *e->telemetry;
    g->all.push_back(*e->telemetry);
}

sonde_context makeCtx(Got* g, double freq, int worker = 0) {
    sonde_config cfg;
    sonde_config_defaults(&cfg);
    cfg.use_worker_thread = worker;
    cfg.enable_all_decoders = 1;
    cfg.enable_rs41 = 1;
    cfg.center_frequency_hz = freq;
    sonde_context ctx = sonde_context_create(&cfg);
    sonde_set_event_callback(ctx, onEvent, g);
    sonde_set_frequency(ctx, freq);
    return ctx;
}

// Packs symbols MSB first (the order a radio FIFO delivers them).
std::vector<uint8_t> packMsbFirst(const std::vector<uint8_t>& sym) {
    std::vector<uint8_t> out((sym.size() + 7) / 8, 0);
    for (size_t i = 0; i < sym.size(); ++i) {
        if (sym[i]) out[i / 8] = static_cast<uint8_t>(out[i / 8] | (0x80u >> (i % 8)));
    }
    return out;
}

// On-air symbols of an RS41 frame after its 8 header bytes (bytes LSB first).
std::vector<uint8_t> rs41Symbols(const uint8_t* frame, size_t len) {
    std::vector<uint8_t> s;
    for (size_t n = 8; n < len; ++n) {
        for (int j = 0; j < 8; ++j) s.push_back((frame[n] >> j) & 1u);
    }
    return s;
}

int pushSymbols(sonde_context ctx, sonde_type type, const std::vector<uint8_t>& sym, bool inverted,
                double ferr = NAN, double rssi = NAN, int64_t t_us = 0) {
    std::vector<uint8_t> s = sym;
    if (inverted) {
        for (auto& b : s) b ^= 1u;
    }
    const std::vector<uint8_t> packed = packMsbFirst(s);
    sonde_radio_symbols in;
    std::memset(&in, 0, sizeof in);
    in.struct_size = sizeof in;
    in.type = type;
    in.data = packed.data();
    in.nbits = s.size();
    in.inverted = inverted ? 1 : 0;
    in.freq_error_hz = ferr;
    in.rssi_dbm = rssi;
    in.time_us = t_us;
    return sonde_push_radio_symbols(ctx, &in);
}

RS41Input rs41Input() {
    RS41Input in;
    in.serial = "S3510987";
    in.frame_counter = 4321;
    in.lat_deg = 12.3;
    in.lon_deg = -34.6;
    in.alt_meters = 12345.0;
    return in;
}

bool checkRs41(const sonde_telemetry& t, const RS41Input& in) {
    SONDE_CHECK(t.type == SONDE_TYPE_RS41);
    SONDE_CHECK(t.crc_ok == 1);
    SONDE_CHECK(std::string(t.serial) == in.serial);
    SONDE_CHECK(t.frame_counter == in.frame_counter);
    SONDE_CHECK_NEAR(t.latitude_deg, in.lat_deg, 1e-5);
    SONDE_CHECK_NEAR(t.longitude_deg, in.lon_deg, 1e-5);
    SONDE_CHECK_NEAR(t.altitude_meters, in.alt_meters, 0.5);
    return true;
}

} // namespace

SONDE_TEST(rs41_frame_decodes_from_symbols_in_both_senses) {
    const RS41Input in = rs41Input();
    uint8_t frame[sonde::rs41::kNDataLen];
    buildRS41Frame(in, frame);
    const std::vector<uint8_t> sym = rs41Symbols(frame, sizeof frame);
    SONDE_CHECK(sym.size() == 312u * 8u);
    for (int inv = 0; inv < 2; ++inv) {
        Got g;
        sonde_context ctx = makeCtx(&g, 404.0e6);
        SONDE_CHECK(pushSymbols(ctx, SONDE_TYPE_RS41, sym, inv != 0, -1234.5, -97.5) == 0);
        SONDE_CHECK(g.crc_ok == 1);
        if (!checkRs41(g.last, in)) return false;
        // Stamped with the listen frequency, the radio's error and RSSI.
        SONDE_CHECK_NEAR(g.last.frequency_hz, 404.0e6, 0.5);
        SONDE_CHECK_NEAR(g.last.frequency_error_hz, -1234.5, 1e-6);
        SONDE_CHECK_NEAR(g.last.rssi_estimate, -97.5, 1e-4);
        sonde_context_destroy(ctx);
    }
    return true;
}

SONDE_TEST(rs41_unknown_rssi_stays_nan_and_error_zero) {
    const RS41Input in = rs41Input();
    uint8_t frame[sonde::rs41::kNDataLen];
    buildRS41Frame(in, frame);
    Got g;
    sonde_context ctx = makeCtx(&g, 403.0e6);
    SONDE_CHECK(pushSymbols(ctx, SONDE_TYPE_RS41, rs41Symbols(frame, sizeof frame), false) == 0);
    SONDE_CHECK(g.crc_ok == 1);
    SONDE_CHECK(std::isnan(g.last.rssi_estimate));
    SONDE_CHECK(g.last.frequency_error_hz == 0.0);
    sonde_context_destroy(ctx);
    return true;
}

SONDE_TEST(rs41_reed_solomon_repairs_injected_bit_errors) {
    const RS41Input in = rs41Input();
    uint8_t frame[sonde::rs41::kNDataLen];
    buildRS41Frame(in, frame);
    std::vector<uint8_t> sym = rs41Symbols(frame, sizeof frame);
    // Eight byte-aligned errors spread over the body (RS(255,231) corrects
    // 12 symbols per interleaved codeword).
    // Symbol byte b is frame byte 8 + b; bytes 10..269 stay inside the
    // 312-byte body.
    for (int k = 0; k < 8; ++k) {
        const size_t at = static_cast<size_t>(10 + 37 * k) * 8 + static_cast<size_t>(k % 8);
        SONDE_CHECK(at < sym.size());
        sym[at] ^= 1u;
    }
    Got g;
    sonde_context ctx = makeCtx(&g, 403.0e6);
    SONDE_CHECK(pushSymbols(ctx, SONDE_TYPE_RS41, sym, false) == 0);
    SONDE_CHECK(g.crc_ok == 1);
    if (!checkRs41(g.last, in)) return false;
    sonde_context_destroy(ctx);
    return true;
}

SONDE_TEST(rs41_noise_after_a_standard_frame_keeps_it_standard) {
    // A radio that captured 510 bytes of a standard frame (it decided the
    // length late, or the frame-type byte was hit): the tail is noise. The
    // AUX probe does not match, so the decoder takes 320 bytes.
    const RS41Input in = rs41Input();
    uint8_t frame[sonde::rs41::kNDataLen];
    buildRS41Frame(in, frame);
    std::vector<uint8_t> sym = rs41Symbols(frame, sizeof frame);
    uint32_t lfsr = 0xACE1u;
    while (sym.size() < 510u * 8u) {
        lfsr = (lfsr >> 1) ^ (-(lfsr & 1u) & 0xB400u);
        sym.push_back(static_cast<uint8_t>(lfsr & 1u));
    }
    Got g;
    sonde_context ctx = makeCtx(&g, 403.0e6);
    SONDE_CHECK(pushSymbols(ctx, SONDE_TYPE_RS41, sym, true) == 0);
    SONDE_CHECK(g.crc_ok == 1);
    if (!checkRs41(g.last, in)) return false;
    sonde_context_destroy(ctx);
    return true;
}

SONDE_TEST(rs41_damaged_frame_is_not_emitted) {
    const RS41Input in = rs41Input();
    uint8_t frame[sonde::rs41::kNDataLen];
    buildRS41Frame(in, frame);
    std::vector<uint8_t> sym = rs41Symbols(frame, sizeof frame);
    for (size_t i = 0; i < sym.size(); i += 3) sym[i] ^= 1u; // a third of all bits
    Got g;
    sonde_context ctx = makeCtx(&g, 403.0e6);
    SONDE_CHECK(pushSymbols(ctx, SONDE_TYPE_RS41, sym, false) == 0);
    SONDE_CHECK(g.crc_ok == 0);
    sonde_context_destroy(ctx);
    return true;
}

SONDE_TEST(bad_input_is_refused) {
    Got g;
    sonde_context ctx = makeCtx(&g, 403.0e6);
    std::vector<uint8_t> sym(312u * 8u, 0);
    const std::vector<uint8_t> packed = packMsbFirst(sym);
    sonde_radio_symbols in;
    std::memset(&in, 0, sizeof in);
    in.struct_size = sizeof in;
    in.type = SONDE_TYPE_RS41;
    in.data = packed.data();
    in.nbits = sym.size();
    in.freq_error_hz = NAN;
    in.rssi_dbm = NAN;
    SONDE_CHECK(sonde_push_radio_symbols(nullptr, &in) == -1);
    SONDE_CHECK(sonde_push_radio_symbols(ctx, nullptr) == -1);
    sonde_radio_symbols b = in;
    b.struct_size = sizeof in - 1;
    SONDE_CHECK(sonde_push_radio_symbols(ctx, &b) == -1);
    b = in;
    b.data = nullptr;
    SONDE_CHECK(sonde_push_radio_symbols(ctx, &b) == -1);
    b = in;
    b.nbits = 312u * 8u - 1u;
    SONDE_CHECK(sonde_push_radio_symbols(ctx, &b) == -1);
    b = in;
    b.type = SONDE_TYPE_M10;
    SONDE_CHECK(sonde_push_radio_symbols(ctx, &b) == -1);
    b = in;
    b.type = SONDE_TYPE_DFM;
    b.nbits = 527;
    SONDE_CHECK(sonde_push_radio_symbols(ctx, &b) == -1);
    SONDE_CHECK(sonde_push_radio_symbols(ctx, &in) == 0); // all zeros: accepted, nothing decodes
    SONDE_CHECK(g.telemetry == 0);
    sonde_context_destroy(ctx);
    return true;
}

namespace {

// Manchester chips of a 280-bit DFM frame after its 16-bit header
// (01 -> 1, 10 -> 0: the second chip carries the bit).
std::vector<uint8_t> dfmChips(const uint8_t bits[280]) {
    std::vector<uint8_t> c;
    for (int i = 16; i < 280; ++i) {
        c.push_back(static_cast<uint8_t>(bits[i] ? 0 : 1));
        c.push_back(static_cast<uint8_t>(bits[i] ? 1 : 0));
    }
    return c;
}

bool runDfm(bool inverted, int worker, int* ok_out, int* epoch_out, std::string* serial_out) {
    const DfmTruth truth = makeDfmTruth(80);
    Got g;
    sonde_context ctx = makeCtx(&g, 402.5e6, worker);
    int64_t t0 = 1000000;
    for (size_t f = 0; f < truth.frames.size(); ++f) {
        const std::vector<uint8_t> chips = dfmChips(truth.frames[f].bits);
        SONDE_CHECK(chips.size() == 528u);
        SONDE_CHECK(pushSymbols(ctx, SONDE_TYPE_DFM, chips, inverted, 800.0, -101.0,
                                t0 + static_cast<int64_t>(f) * 224000) == 0);
        // A worker context sheds half its backlog past 64 queued jobs (the
        // context's overrun policy): a real radio delivers 4.5 frames a
        // second, so drain it as the device would never outrun it.
        if (worker && f % 8 == 7) sonde_flush(ctx);
    }
    sonde_flush(ctx);
    SONDE_CHECK(sonde_get_queue_overruns(ctx) == 0);
    int epoch = 0;
    for (const auto& t : g.all) {
        if (t.position_epoch_complete) ++epoch;
    }
    *ok_out = g.telemetry;
    *epoch_out = epoch;
    *serial_out = g.last.serial;
    if (g.telemetry > 0) {
        SONDE_CHECK(g.last.type == SONDE_TYPE_DFM || g.last.type == SONDE_TYPE_DFM17);
        SONDE_CHECK_NEAR(g.last.frequency_error_hz, 800.0, 1e-6);
        SONDE_CHECK_NEAR(g.last.rssi_estimate, -101.0, 1e-4);
        SONDE_CHECK_NEAR(g.last.frequency_hz, 402.5e6, 0.5);
    }
    sonde_context_destroy(ctx);
    return true;
}

} // namespace

SONDE_TEST(dfm_frames_decode_from_chips_in_both_senses_with_a_slot_clock) {
    for (int inv = 0; inv < 2; ++inv) {
        int n = 0, epoch = 0;
        std::string serial;
        if (!runDfm(inv != 0, 0, &n, &epoch, &serial)) return false;
        std::printf("  dfm inverted=%d: %d telemetry, %d epoch-complete, serial '%s'\n", inv, n, epoch,
                    serial.c_str());
        SONDE_CHECK(n > 40);          // position-bearing frames after the first fix
        SONDE_CHECK(epoch > 10);      // the slot clock lets the epoch gates pass
        SONDE_CHECK(!serial.empty()); // the 0xA serial halves assembled
    }
    return true;
}

SONDE_TEST(worker_thread_context_matches_synchronous) {
    int n0 = 0, e0 = 0, n1 = 0, e1 = 0;
    std::string s0, s1;
    if (!runDfm(false, 0, &n0, &e0, &s0)) return false;
    if (!runDfm(false, 1, &n1, &e1, &s1)) return false;
    SONDE_CHECK(n0 == n1);
    SONDE_CHECK(e0 == e1);
    SONDE_CHECK(s0 == s1);
    return true;
}

SONDE_TEST(decoder_gates_apply_to_radio_symbols) {
    const RS41Input in = rs41Input();
    uint8_t frame[sonde::rs41::kNDataLen];
    buildRS41Frame(in, frame);
    const DfmTruth truth = makeDfmTruth(40);
    Got g;
    sonde_context ctx = makeCtx(&g, 403.0e6);
    sonde_set_decoders(ctx, 0, 1); // RS41 off
    SONDE_CHECK(pushSymbols(ctx, SONDE_TYPE_RS41, rs41Symbols(frame, sizeof frame), false) == 0);
    SONDE_CHECK(g.telemetry == 0);
    sonde_set_decoders(ctx, 1, 0); // DFM off
    for (size_t f = 0; f < truth.frames.size(); ++f) {
        SONDE_CHECK(pushSymbols(ctx, SONDE_TYPE_DFM, dfmChips(truth.frames[f].bits), false, NAN, NAN,
                                static_cast<int64_t>(f) * 224000) == 0);
    }
    SONDE_CHECK(g.telemetry == 0);
    SONDE_CHECK(pushSymbols(ctx, SONDE_TYPE_RS41, rs41Symbols(frame, sizeof frame), false) == 0);
    SONDE_CHECK(g.crc_ok == 1);
    sonde_context_destroy(ctx);
    return true;
}

SONDE_TEST(dfm_retune_resets_the_serial_accumulator) {
    // The serial assembled on one listen frequency must not carry onto the
    // next: after sonde_set_frequency moves, the accumulator starts empty.
    const DfmTruth truth = makeDfmTruth(80);
    Got g;
    sonde_context ctx = makeCtx(&g, 402.5e6);
    for (size_t f = 0; f < truth.frames.size(); ++f) {
        pushSymbols(ctx, SONDE_TYPE_DFM, dfmChips(truth.frames[f].bits), false, NAN, NAN,
                    static_cast<int64_t>(f) * 224000);
    }
    SONDE_CHECK(g.telemetry > 0 && g.last.serial[0] != 0);
    sonde_set_frequency(ctx, 405.1e6);
    g = Got{};
    // Two frames on the new frequency: position channels are back to unseen,
    // so nothing (or nothing carrying the old serial) is emitted.
    for (size_t f = 0; f < 2; ++f) {
        pushSymbols(ctx, SONDE_TYPE_DFM, dfmChips(truth.frames[f].bits), false, NAN, NAN,
                    static_cast<int64_t>(100 + f) * 224000);
    }
    for (const auto& t : g.all) SONDE_CHECK(t.serial[0] == 0);
    sonde_context_destroy(ctx);
    return true;
}

int main() { return runAll(); }
