// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 Clive Blackledge
//
// DFM CONF-structure detector tests (dfm_decoder.cpp handleConf).
//
// The detector under test is a state machine over the MEASURED structure of
// the CONF rotation. The measurement record lives at handleConf in
// dfm_decoder.cpp
// (survey of all three off-air captures); the synthetic sequences below
// REPRODUCE that measured rotation — including the exact observed payload
// words and the frame slots they arrived in — so the detector-level tests
// are pinned to off-air reality, not to a private convention. The two
// pipeline tests at the end assert that the observable outputs on the real
// captures (serial, confirmation, generation) still match the SondeHub
// ground truth for those flights.

#include "test_harness.h"
#include "dfm_frame_builder.h"
#include "dfm_decoder.h"
#include "numeric_profile.h"
#include "pipeline.h"

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <vector>

using namespace sonde::test;

namespace {

// CONF block with an arbitrary 24-bit payload (nibble 1 most significant).
void fillConfPayload(uint8_t nib[7], uint8_t ch, uint32_t payload24) {
    nib[0] = ch;
    for (int i = 0; i < 6; ++i)
        nib[1 + i] = uint8_t((payload24 >> (20 - 4 * i)) & 0xF);
}

// Decode one frame carrying the given CONF block and inert DAT channels,
// stamped at the given frame slot.
bool pushConf(sonde::DFMDecoder& dec, int64_t slot, uint8_t ch,
              uint32_t payload24, sonde::Telemetry& t) {
    uint8_t conf[7], dat1[13], dat2[13], bits[280];
    fillConfPayload(conf, ch, payload24);
    fillDat(dat1, 0, 0, 15);
    fillDat(dat2, 0, 0, 15);
    buildDfmFrame(bits, conf, dat1, dat2);
    dec.noteFrameSlot(slot);
    t = sonde::Telemetry{};
    return dec.decodeBits(bits, 280, t);
}

// The measured serial words of ground-truth flight 25045244 (see the survey
// in dfm_decoder.cpp): 0xC marker + 16-bit half + half-index nibble.
constexpr uint32_t kHiHalfWord = 0xC017E0; // half 0x017E, index 0 (high)
constexpr uint32_t kLoHalfWord = 0xC28FC1; // half 0x28FC, index 1 (low)
// 0x017E28FC = 25045244.

} // namespace

// ---- The measured rotation drives the detector to a corroborated DFM17 ----
//
// Replays the high-slot visits of the real 30 s capture VERBATIM — channels,
// payload words, and frame slots, including the idle visit at slot 33 that
// was lost to noise — and asserts the detector's stage, its outputs, and its
// corroboration counters at each step. This is the derivation record turned
// into an executable pin.
SONDE_TEST(dfm_detector_follows_the_measured_rotation_to_corroborated_dfm17) {
    sonde::DFMDecoder dec;
    sonde::Telemetry t;

    // Fresh detector: surveying, nothing identified, nothing asserted.
    auto s = dec.configStatus();
    SONDE_CHECK(s.stage == sonde::DFMConfigStatus::Stage::Surveying);
    SONDE_CHECK(s.serial_slot == 0 && s.idle_slot == 0);
    SONDE_CHECK(!s.generation_corroborated);
    SONDE_CHECK(s.serial_assemblies == 0 && s.cycle_slots == 0);

    // slot 1: idle word on channel 9 (payload 000000, as measured). The
    // idle slot is identified and names the serial slot: the rotation slot
    // after it (0xA). No serial exists yet, so no generation is asserted.
    SONDE_CHECK(pushConf(dec, 1, 0x9, 0x000000, t));
    s = dec.configStatus();
    SONDE_CHECK(s.stage == sonde::DFMConfigStatus::Stage::SlotIdentified);
    SONDE_CHECK(s.idle_slot == 9 && s.idle_marker == 0);
    SONDE_CHECK(s.serial_slot == 0xA);
    SONDE_CHECK(!s.legacy_serial);
    SONDE_CHECK(s.idle_sightings == 1);
    SONDE_CHECK(t.type == sonde::Type::DFM); // family only — never a guess

    // slot 5: the high half of the serial on slot 0xA (measured word).
    SONDE_CHECK(pushConf(dec, 5, 0xA, kHiHalfWord, t));
    s = dec.configStatus();
    SONDE_CHECK(s.stage == sonde::DFMConfigStatus::Stage::SlotIdentified);
    SONDE_CHECK(t.serial.empty()); // half an assembly is not a serial

    // slots 9..29: the rest of the measured rotation — references, battery,
    // and the marker-0 config words on 6/7/8. None of these may move the
    // detector off slot 0xA (in particular ch 7/8, whose bare marker-0
    // words must never IDENTIFY a serial slot).
    SONDE_CHECK(pushConf(dec, 9, 0x3, 0xC66B52, t));
    SONDE_CHECK(pushConf(dec, 13, 0x4, 0x867DE2, t));
    SONDE_CHECK(pushConf(dec, 17, 0x5, 0x015030, t));
    SONDE_CHECK(pushConf(dec, 21, 0x6, 0x07C3A0, t));
    SONDE_CHECK(pushConf(dec, 25, 0x7, 0x001B70, t));
    SONDE_CHECK(pushConf(dec, 29, 0x8, 0x07E900, t));
    s = dec.configStatus();
    SONDE_CHECK(s.serial_slot == 0xA);
    SONDE_CHECK(t.serial.empty());

    // (slot 33: the idle visit lost to noise in the real capture.)

    // slot 37: the low half completes the FIRST assembly: the serial is
    // published at once (unconfirmed), and — slot 0xA being the one
    // corroborated dfmcode — the DFM17 generation is asserted.
    SONDE_CHECK(pushConf(dec, 37, 0xA, kLoHalfWord, t));
    s = dec.configStatus();
    SONDE_CHECK(s.stage == sonde::DFMConfigStatus::Stage::SerialAccepted);
    SONDE_CHECK(t.serial == "25045244" && !t.serial_confirmed);
    SONDE_CHECK(t.type == sonde::Type::DFM17 && t.subtype == "DFM17");
    SONDE_CHECK(s.generation_corroborated);
    SONDE_CHECK(s.serial_assemblies == 1);
    SONDE_CHECK(s.serial_corroborations == 1); // only itself so far

    // slot 65: the next idle visit. The rotation period measures 64 slots
    // here BECAUSE the slot-33 visit was lost — an inflated interval, which
    // may only ever reset the confirmation count, never forge a period.
    SONDE_CHECK(pushConf(dec, 65, 0x9, 0x000000, t));
    s = dec.configStatus();
    SONDE_CHECK(s.idle_sightings == 2);
    SONDE_CHECK(s.cycle_slots == 64 && s.cycle_confirmations == 1);

    // slots 69 + 101: the second assembly matches: CONFIRMED, two
    // assemblies corroborate the value.
    SONDE_CHECK(pushConf(dec, 69, 0xA, kHiHalfWord, t));
    SONDE_CHECK(pushConf(dec, 97, 0x9, 0x000000, t)); // idle: interval 32
    SONDE_CHECK(pushConf(dec, 101, 0xA, kLoHalfWord, t));
    s = dec.configStatus();
    SONDE_CHECK(s.stage == sonde::DFMConfigStatus::Stage::SerialConfirmed);
    SONDE_CHECK(t.serial == "25045244" && t.serial_confirmed);
    SONDE_CHECK(s.serial_assemblies == 2 && s.serial_corroborations == 2);
    SONDE_CHECK(s.cycle_slots == 32 && s.cycle_confirmations == 1);

    // slot 129: one more idle visit at the same interval corroborates the
    // measured 32-slot rotation period.
    SONDE_CHECK(pushConf(dec, 129, 0x9, 0x000000, t));
    s = dec.configStatus();
    SONDE_CHECK(s.cycle_slots == 32 && s.cycle_confirmations == 2);
    SONDE_CHECK(s.idle_sightings == 4);
    return true;
}

// ---- A single FEC-miscorrected channel id is absorbed -----------------------
//
// A field-observed failure: one CONF
// word arrives with its channel-id nibble miscorrected. An ESTABLISHED
// detector must absorb one bogus idle word, one bogus serial-shaped word,
// and one corrupt half-index without being knocked off its slot or losing
// the confirmed serial — while a CORROBORATED conflict (the same new idle
// slot twice) does re-point the survey, because a repeat is evidence, not
// noise.
SONDE_TEST(dfm_detector_absorbs_single_miscorrected_channel_ids) {
    sonde::DFMDecoder dec;
    sonde::Telemetry t;

    // Establish: idle 9, serial 25045244 confirmed on slot 0xA.
    SONDE_CHECK(pushConf(dec, 1, 0x9, 0x000000, t));
    SONDE_CHECK(pushConf(dec, 5, 0xA, kHiHalfWord, t));
    SONDE_CHECK(pushConf(dec, 37, 0xA, kLoHalfWord, t));
    SONDE_CHECK(pushConf(dec, 69, 0xA, kHiHalfWord, t));
    SONDE_CHECK(pushConf(dec, 101, 0xA, kLoHalfWord, t));
    SONDE_CHECK(t.serial == "25045244" && t.serial_confirmed);

    // One idle-looking word on a wrong channel (id nibble miscorrected to
    // 0xB): held, not adopted. The detector stays on idle 9 / serial 0xA.
    SONDE_CHECK(pushConf(dec, 105, 0xB, 0x000000, t));
    auto s = dec.configStatus();
    SONDE_CHECK(s.idle_slot == 9 && s.serial_slot == 0xA);
    SONDE_CHECK(t.serial == "25045244" && t.serial_confirmed);

    // The genuine idle slot returns: the held candidate is superseded (a
    // miscorrection never repeats), and a LATER single bogus sighting still
    // does not move anything.
    SONDE_CHECK(pushConf(dec, 129, 0x9, 0x000000, t));
    SONDE_CHECK(pushConf(dec, 133, 0xC, 0x000000, t));
    s = dec.configStatus();
    SONDE_CHECK(s.idle_slot == 9 && s.serial_slot == 0xA);

    // One serial-SHAPED word on a wrong channel (0xC marker + half index,
    // id miscorrected to 7): a single structural sighting is held, never
    // eligible — the serial slot stays 0xA and no half is collected there.
    SONDE_CHECK(pushConf(dec, 137, 0x7, 0xC12340, t));
    s = dec.configStatus();
    SONDE_CHECK(s.serial_slot == 0xA);
    SONDE_CHECK(t.serial == "25045244" && t.serial_confirmed);

    // A corrupt half-index nibble on the true slot (0xC marker, index 5):
    // the collected halves are discarded (no chimera assembly), the serial
    // survives, and the next clean assembly still confirms.
    SONDE_CHECK(pushConf(dec, 141, 0xA, 0xC12345, t));
    SONDE_CHECK(pushConf(dec, 145, 0xA, kHiHalfWord, t));
    SONDE_CHECK(pushConf(dec, 149, 0xA, kLoHalfWord, t));
    s = dec.configStatus();
    SONDE_CHECK(t.serial == "25045244" && t.serial_confirmed);
    SONDE_CHECK(s.serial_assemblies == 3 && s.serial_corroborations == 3);

    // CORROBORATED conflict: the same new idle slot twice IS evidence (a
    // one-off miscorrection never repeats) and re-points the survey. The
    // accepted serial is untouched — only a disagreeing assembly (or a
    // confirmed clock relocation) may invalidate identity.
    SONDE_CHECK(pushConf(dec, 153, 0xB, 0x000000, t));
    SONDE_CHECK(pushConf(dec, 157, 0xB, 0x000000, t));
    s = dec.configStatus();
    SONDE_CHECK(s.idle_slot == 0xB);
    SONDE_CHECK(t.serial == "25045244" && t.serial_confirmed);
    return true;
}

// ---- REGRESSION: one miscorrected MARKER nibble must not flip the format ----
//
// After establishing serial 25045244 confirmed / DFM17 (idle 9, marker 0), a
// single frame carries CONF (ch 9, payload 0x800000) — the REAL idle word
// with exactly one FEC-miscorrected nibble (marker 8, low 20 bits still
// zero). A detector that adopts the marker at once (idle=9 marker=8
// legacy=1) misreads the next genuine 0xA half word (0xC017E0) as a legacy
// 24-bit serial "C017E0", which disagrees with the accepted serial and wipes
// the CONFIRMED identity via invalidateForNewEmitter, publishing a bogus
// DFM06 record and losing ~15 s of accumulation per corruption event. The
// marker-corroboration rule closes it: the change is HELD as a candidate, the
// serial interpretation stays 32-bit, and nothing is wiped or misread.
SONDE_TEST(dfm_detector_holds_a_single_miscorrected_idle_marker) {
    sonde::DFMDecoder dec;
    sonde::Telemetry t;

    // Establish: idle 9 (marker 0), serial 25045244 confirmed, DFM17.
    SONDE_CHECK(pushConf(dec, 1, 0x9, 0x000000, t));
    SONDE_CHECK(pushConf(dec, 5, 0xA, kHiHalfWord, t));
    SONDE_CHECK(pushConf(dec, 37, 0xA, kLoHalfWord, t));
    SONDE_CHECK(pushConf(dec, 69, 0xA, kHiHalfWord, t));
    SONDE_CHECK(pushConf(dec, 101, 0xA, kLoHalfWord, t));
    SONDE_CHECK(t.serial == "25045244" && t.serial_confirmed);
    SONDE_CHECK(t.type == sonde::Type::DFM17);

    // The corrupted frame: the TRUE idle channel, marker nibble
    // miscorrected to 8. The change is held — the effective marker stays 0,
    // the format does not flip, and this frame's record is untouched.
    SONDE_CHECK(pushConf(dec, 105, 0x9, 0x800000, t));
    auto s = dec.configStatus();
    SONDE_CHECK(s.idle_slot == 9);
    SONDE_CHECK(s.idle_marker == 0);            // NOT adopted
    SONDE_CHECK(!s.legacy_serial);              // format did NOT flip
    SONDE_CHECK(s.idle_marker_candidate_held && s.idle_marker_candidate == 8);
    SONDE_CHECK(t.serial == "25045244" && t.serial_confirmed);

    // The next genuine 0xA half word: still read as a 16-bit half under the
    // 32-bit format — NOT as a disagreeing 24-bit serial. The confirmed
    // identity survives; no wipe, no bogus DFM06 record.
    SONDE_CHECK(pushConf(dec, 133, 0xA, kHiHalfWord, t));
    s = dec.configStatus();
    SONDE_CHECK(t.serial == "25045244" && t.serial_confirmed);
    SONDE_CHECK(t.type == sonde::Type::DFM17 && t.subtype == "DFM17");
    SONDE_CHECK(s.stage == sonde::DFMConfigStatus::Stage::SerialConfirmed);
    SONDE_CHECK(s.idle_slot == 9 && s.serial_slot == 0xA); // detector intact

    // The genuine all-zero idle word returns (~7 s later in the field): the
    // held candidate is dropped — a miscorrection never repeats.
    SONDE_CHECK(pushConf(dec, 161, 0x9, 0x000000, t));
    s = dec.configStatus();
    SONDE_CHECK(!s.idle_marker_candidate_held);
    SONDE_CHECK(s.idle_marker == 0 && !s.legacy_serial);

    // The assembly completes and keeps corroborating the accepted serial —
    // the accumulation a wipe would throw away.
    SONDE_CHECK(pushConf(dec, 165, 0xA, kLoHalfWord, t));
    s = dec.configStatus();
    SONDE_CHECK(t.serial == "25045244" && t.serial_confirmed);
    SONDE_CHECK(s.serial_assemblies == 3 && s.serial_corroborations == 3);
    return true;
}

// ---- Genuine DFM-06: a SUSTAINED nonzero marker still selects legacy --------
//
// The corroboration rule must not disable legacy support. A fresh detector
// bootstraps from the legacy idle word on first sight (nothing accumulated is
// at risk before anything has been accepted), the sustained marker keeps the
// interpretation pinned, and the 24-bit serial publishes and confirms exactly
// as before. The (idle 5, marker 8) point is the one legacy encoding this
// repo's fixtures corroborate — see the honest note at handleConf: it cannot
// be re-anchored without a real DFM-06 capture.
SONDE_TEST(dfm_detector_recognises_a_genuine_dfm06_with_sustained_marker) {
    sonde::DFMDecoder dec;
    sonde::Telemetry t;

    // Bootstrap: the first idle sighting adopts slot AND marker (fresh
    // detector — the corroboration hold protects established state, of which
    // there is none yet).
    SONDE_CHECK(pushConf(dec, 1, 0x5, 0x800000, t));
    auto s = dec.configStatus();
    SONDE_CHECK(s.idle_slot == 5 && s.idle_marker == 8);
    SONDE_CHECK(s.legacy_serial);
    SONDE_CHECK(s.serial_slot == 6); // idle adjacency

    // The 24-bit serial on the adjacent slot: published at once, unconfirmed.
    SONDE_CHECK(pushConf(dec, 5, 0x6, 0xABC123, t));
    SONDE_CHECK(t.serial == "ABC123" && !t.serial_confirmed);
    SONDE_CHECK(t.type == sonde::Type::DFM06 && t.subtype == "DFM06");

    // Sustained marker: every idle revisit agrees; nothing is held.
    SONDE_CHECK(pushConf(dec, 33, 0x5, 0x800000, t));
    s = dec.configStatus();
    SONDE_CHECK(s.idle_marker == 8 && s.legacy_serial);
    SONDE_CHECK(!s.idle_marker_candidate_held);

    // The repeat confirms the serial.
    SONDE_CHECK(pushConf(dec, 37, 0x6, 0xABC123, t));
    s = dec.configStatus();
    SONDE_CHECK(t.serial == "ABC123" && t.serial_confirmed);
    SONDE_CHECK(t.type == sonde::Type::DFM06);
    SONDE_CHECK(s.stage == sonde::DFMConfigStatus::Stage::SerialConfirmed);

    // Symmetric protection: ONE corrupted idle word whose marker nibble was
    // knocked to 0 must not flip a genuine DFM-06 back to the 32-bit
    // interpretation either — the hold works in both directions.
    SONDE_CHECK(pushConf(dec, 65, 0x5, 0x000000, t));
    s = dec.configStatus();
    SONDE_CHECK(s.idle_marker == 8 && s.legacy_serial);
    SONDE_CHECK(s.idle_marker_candidate_held && s.idle_marker_candidate == 0);
    SONDE_CHECK(pushConf(dec, 69, 0x6, 0xABC123, t));
    SONDE_CHECK(t.serial == "ABC123" && t.serial_confirmed);
    return true;
}

// ---- Raw frame bytes reach the capture path ---------------------------------
//
// The development capture switch needs the frame bytes in
// Telemetry::raw_frame_hex. Every
// accepted frame must carry the full 280-bit received frame packed MSB-first:
// 35 bytes = 70 uppercase hex chars, headed by the 0x45CF sync word, byte-
// exact against an independent packing of the same frame, and strictly
// per-frame (never a stale copy of an earlier frame's bytes).
SONDE_TEST(dfm_emits_raw_frame_hex_on_every_accepted_frame) {
    sonde::DFMDecoder dec;
    sonde::Telemetry t;
    SONDE_CHECK(pushConf(dec, 1, 0x9, 0x000000, t));
    SONDE_CHECK(t.raw_frame_hex.size() == 70);
    SONDE_CHECK(t.raw_frame_hex.compare(0, 4, "45CF") == 0);

    // Byte-exact: pack the identical frame independently and compare.
    uint8_t conf[7], dat1[13], dat2[13], bits[280];
    fillConfPayload(conf, 0x9, 0x000000);
    fillDat(dat1, 0, 0, 15);
    fillDat(dat2, 0, 0, 15);
    buildDfmFrame(bits, conf, dat1, dat2);
    std::string expect;
    for (int i = 0; i < 35; ++i) {
        int byte = 0;
        for (int b = 0; b < 8; ++b) byte = (byte << 1) | (bits[8 * i + b] & 1);
        char hx[3];
        std::snprintf(hx, sizeof(hx), "%02X", byte);
        expect += hx;
    }
    SONDE_CHECK(t.raw_frame_hex == expect);

    // A different frame yields different bytes: per-frame, not accumulated.
    sonde::Telemetry t2;
    SONDE_CHECK(pushConf(dec, 5, 0xA, kHiHalfWord, t2));
    SONDE_CHECK(t2.raw_frame_hex.size() == 70);
    SONDE_CHECK(t2.raw_frame_hex != t.raw_frame_hex);
    return true;
}

// ---- Generation change mid-stream (DFM17 emitter replaced by a DFM06) ------
//
// Frequency-reuse relaunch across GENERATIONS: after a confirmed DFM17, a
// legacy unit appears on the same frequency. Its idle word (slot 5, nonzero
// marker — the one legacy point this repo's fixtures corroborate) must first
// CORROBORATE before re-pointing the survey; its 24-bit serial then
// disagrees with the accepted serial and invalidates the whole accumulator,
// exactly like the same-generation relaunch. Nothing of the old unit — least
// of all the confirmed flag or the DFM17 subtype — may survive.
SONDE_TEST(dfm_detector_handles_a_generation_change_mid_stream) {
    sonde::DFMDecoder dec;
    sonde::Telemetry t;

    // Confirmed DFM17 (as measured).
    SONDE_CHECK(pushConf(dec, 1, 0x9, 0x000000, t));
    SONDE_CHECK(pushConf(dec, 5, 0xA, kHiHalfWord, t));
    SONDE_CHECK(pushConf(dec, 37, 0xA, kLoHalfWord, t));
    SONDE_CHECK(pushConf(dec, 69, 0xA, kHiHalfWord, t));
    SONDE_CHECK(pushConf(dec, 101, 0xA, kLoHalfWord, t));
    SONDE_CHECK(t.serial == "25045244" && t.serial_confirmed);
    SONDE_CHECK(t.type == sonde::Type::DFM17);

    // The legacy unit's idle word (slot 5, marker 8): first sighting held —
    // the established survey absorbs it; no format flip yet.
    SONDE_CHECK(pushConf(dec, 200, 0x5, 0x800000, t));
    auto s = dec.configStatus();
    SONDE_CHECK(s.idle_slot == 9 && !s.legacy_serial);

    // The repeat corroborates: survey re-points to idle 5, legacy format.
    // The accepted serial is NOT invalidated by the survey alone.
    SONDE_CHECK(pushConf(dec, 204, 0x5, 0x800000, t));
    s = dec.configStatus();
    SONDE_CHECK(s.idle_slot == 5 && s.idle_marker == 8);
    SONDE_CHECK(s.legacy_serial);
    SONDE_CHECK(t.serial == "25045244" && t.serial_confirmed);

    // The legacy serial word on the adjacent slot (6) DISAGREES with the
    // accepted serial: the whole accumulator is invalidated; the new serial
    // publishes at once, unconfirmed, and the format determines DFM06.
    SONDE_CHECK(pushConf(dec, 208, 0x6, 0xABC123, t));
    s = dec.configStatus();
    SONDE_CHECK(t.serial == "ABC123");
    SONDE_CHECK(!t.serial_confirmed); // confirmation did NOT survive
    SONDE_CHECK(t.type == sonde::Type::DFM06 && t.subtype == "DFM06");
    SONDE_CHECK(s.stage == sonde::DFMConfigStatus::Stage::SerialAccepted);

    // The wipe cleared the survey too (nothing of the old emitter may seed
    // the new one): the legacy unit re-pins from its OWN idle frames, and
    // the repeat then confirms.
    SONDE_CHECK(pushConf(dec, 212, 0x5, 0x800000, t));
    SONDE_CHECK(pushConf(dec, 216, 0x6, 0xABC123, t));
    s = dec.configStatus();
    SONDE_CHECK(t.serial == "ABC123" && t.serial_confirmed);
    SONDE_CHECK(t.type == sonde::Type::DFM06);
    SONDE_CHECK(s.stage == sonde::DFMConfigStatus::Stage::SerialConfirmed);
    SONDE_CHECK(s.legacy_serial);
    // No frame-slot plumbing gymnastics here: the cycle measurement simply
    // reports what it measured for the new survey — honesty over drama.
    return true;
}

// ---- New emitter, same generation: confidence resets across the wipe --------
//
// The serial-disagreement invalidation itself is pinned by the relaunch
// tests in test_other_sondes.cpp; what THIS test adds is the confidence
// contract across the wipe: the corroboration counters must restart at 1
// (only the disagreeing frame's own assembly vouches for the new value) and
// climb again with real repeats — a stale confidence surviving the wipe
// would be exactly the silent overclaim the detector exists to prevent.
SONDE_TEST(dfm_detector_confidence_restarts_with_a_new_emitter) {
    sonde::DFMDecoder dec;
    sonde::Telemetry t;

    SONDE_CHECK(pushConf(dec, 1, 0x9, 0x000000, t));
    SONDE_CHECK(pushConf(dec, 5, 0xA, kHiHalfWord, t));
    SONDE_CHECK(pushConf(dec, 37, 0xA, kLoHalfWord, t));
    SONDE_CHECK(pushConf(dec, 69, 0xA, kHiHalfWord, t));
    SONDE_CHECK(pushConf(dec, 101, 0xA, kLoHalfWord, t));
    auto s = dec.configStatus();
    SONDE_CHECK(s.serial_assemblies == 2 && s.serial_corroborations == 2);

    // Sonde B (26011111 = 0x018CE5E7) on the same slot: the completing
    // half is the disagreement -> wipe -> B accepted unconfirmed with the
    // counters restarted at 1.
    const uint32_t snB = 26011111u;
    auto halfWord = [](uint16_t half, uint8_t hl) {
        return (0xCu << 20) | (uint32_t(half) << 4) | hl;
    };
    SONDE_CHECK(pushConf(dec, 133, 0xA, halfWord(uint16_t(snB >> 16), 0), t));
    SONDE_CHECK(pushConf(dec, 165, 0xA, halfWord(uint16_t(snB & 0xFFFF), 1), t));
    s = dec.configStatus();
    SONDE_CHECK(t.serial == "26011111" && !t.serial_confirmed);
    SONDE_CHECK(s.stage == sonde::DFMConfigStatus::Stage::SerialAccepted);
    SONDE_CHECK(s.serial_assemblies == 1 && s.serial_corroborations == 1);
    // The wipe re-seeded the serial slot from the disagreeing frame itself
    // (it just carried a full assembly — the strongest structural evidence),
    // so B keeps assembling without waiting for its idle slot.
    SONDE_CHECK(s.serial_slot == 0xA);

    // B's repeat confirms; the corroboration count reflects exactly the
    // evidence seen under B, nothing inherited from A.
    SONDE_CHECK(pushConf(dec, 197, 0xA, halfWord(uint16_t(snB >> 16), 0), t));
    SONDE_CHECK(pushConf(dec, 229, 0xA, halfWord(uint16_t(snB & 0xFFFF), 1), t));
    s = dec.configStatus();
    SONDE_CHECK(t.serial == "26011111" && t.serial_confirmed);
    SONDE_CHECK(s.serial_assemblies == 2 && s.serial_corroborations == 2);
    return true;
}

// ---- Cycle measurement is honest: unmeasured without the slot clock ---------
//
// When the caller never plumbs noteFrameSlot (every frame stamps slot 0),
// the rotation period is UNMEASURABLE — and the status must say so (0), not
// report a fabricated period from a frozen clock.
SONDE_TEST(dfm_detector_reports_cycle_unmeasured_without_slot_clock) {
    sonde::DFMDecoder dec;
    sonde::Telemetry t;
    for (int i = 0; i < 4; ++i) {
        SONDE_CHECK(pushConf(dec, 0, 0x9, 0x000000, t)); // slot never advances
    }
    auto s = dec.configStatus();
    SONDE_CHECK(s.idle_sightings == 4);
    SONDE_CHECK(s.cycle_slots == 0 && s.cycle_confirmations == 0);
    return true;
}

// ---- Real capture: serial + generation still match SondeHub ground truth ----
//
// The 30 s off-air capture of flight 25045244 (SondeHub: DFM17): the
// detector must produce these observable outcomes — anonymous generic-DFM
// records first, then
// serial 25045244 accepted, then confirmed, subtype DFM17 — and never emit
// any other serial value.
SONDE_TEST(dfm_detector_real_capture_serial_and_generation_match_ground_truth) {
    FILE* f = std::fopen(SONDE_TESTDATA_DIR "/dfm_real_serial_iq50k_i16.bin", "rb");
    SONDE_CHECK(f != nullptr);
    std::vector<int16_t> raw;
    int16_t buf[8192];
    size_t got_n;
    while ((got_n = std::fread(buf, sizeof(int16_t), 8192, f)) > 0) {
        raw.insert(raw.end(), buf, buf + got_n);
    }
    std::fclose(f);
    SONDE_CHECK(raw.size() == 3001550);

    sonde::Pipeline pipe;
    pipe.setCenterFrequency(405.800e6);
    pipe.setChannelBandwidthHz(12000.0);
    std::vector<sonde::Telemetry> got;
    pipe.setTelemetryCallback([&](const sonde::Telemetry& t) { got.push_back(t); });
    constexpr size_t kChunkPairs = 65536;
    const size_t pairs = raw.size() / 2;
    for (size_t off = 0; off < pairs; off += kChunkPairs) {
        pipe.pushIQInt16(raw.data() + 2 * off, std::min(kChunkPairs, pairs - off),
                         50000.0, 405.800e6);
    }

#if SONDE_EMBEDDED
    // Embedded DFM lane decodes every reference frame plus ~10 more here.
    SONDE_CHECK(got.size() >= 105 && got.size() <= 115);
#else
    SONDE_CHECK(got.size() >= 97 && got.size() <= 107);
#endif
    // Before the first complete assembly: anonymous, generic family, no
    // subtype ever guessed.
    SONDE_CHECK(got.front().serial.empty());
    SONDE_CHECK(got.front().type == sonde::Type::DFM);
    SONDE_CHECK(got.front().subtype.empty());
    // Once named: the ground-truth serial and generation, nothing else,
    // with an unconfirmed phase preceding confirmation.
    bool sawUnconfirmed = false, confirmed = false;
    for (const auto& t : got) {
        if (t.serial.empty()) {
            SONDE_CHECK(!confirmed);
            continue;
        }
        SONDE_CHECK(t.serial == "25045244");
        SONDE_CHECK(t.type == sonde::Type::DFM17);
        SONDE_CHECK(t.subtype == "DFM17");
        if (t.serial_confirmed) confirmed = true;
        else { SONDE_CHECK(!confirmed); sawUnconfirmed = true; }
    }
#if SONDE_DECODER_TRUST_GATES
    // Trust gates: an assembly with a half from a damaged CONF block is
    // held unpublished until repeated, so the first published sighting may
    // already be the confirmed one.
    (void)sawUnconfirmed;
    SONDE_CHECK(confirmed);
#else
    SONDE_CHECK(sawUnconfirmed && confirmed);
#endif
    SONDE_CHECK(got.back().serial == "25045244" && got.back().serial_confirmed);
    return true;
}

// ---- Real capture: no assembly in 2.75 s -> generic family, no serial -------
//
// The 2.75 s capture (dfm_real_iq250k) contains one idle visit and one
// serial-half visit but no complete assembly: every record must stay
// anonymous generic DFM (the unit IS a DFM17 per SondeHub — reporting the
// family instead of guessing is the honesty rule under test).
SONDE_TEST(dfm_detector_real_capture_without_assembly_stays_generic) {
    FILE* f = std::fopen(SONDE_TESTDATA_DIR "/dfm_real_iq250k_i16.bin", "rb");
    SONDE_CHECK(f != nullptr);
    std::vector<int16_t> raw;
    int16_t buf[8192];
    size_t got_n;
    while ((got_n = std::fread(buf, sizeof(int16_t), 8192, f)) > 0) {
        raw.insert(raw.end(), buf, buf + got_n);
    }
    std::fclose(f);
    SONDE_CHECK(raw.size() == 1375000);

    sonde::Pipeline pipe;
    pipe.setCenterFrequency(405.801190e6);
    pipe.setChannelBandwidthHz(12000.0);
    std::vector<sonde::Telemetry> got;
    pipe.setTelemetryCallback([&](const sonde::Telemetry& t) { got.push_back(t); });
    constexpr size_t kChunkPairs = 65536;
    const size_t pairs = raw.size() / 2;
    for (size_t off = 0; off < pairs; off += kChunkPairs) {
        pipe.pushIQInt16(raw.data() + 2 * off, std::min(kChunkPairs, pairs - off),
                         250000.0, 405.800e6);
    }

    SONDE_CHECK(got.size() == 9);
    for (const auto& t : got) {
        SONDE_CHECK(t.serial.empty());
        SONDE_CHECK(!t.serial_confirmed);
        SONDE_CHECK(t.type == sonde::Type::DFM);
        SONDE_CHECK(t.subtype.empty());
    }
    return true;
}

int main() { return runAll(); }
