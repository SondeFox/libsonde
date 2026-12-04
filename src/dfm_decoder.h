// SPDX-License-Identifier: Apache-2.0
//
// Copyright (c) 2026 Clive Blackledge
//
// Not derived from any GPL-licensed source. See LICENSE and PROVENANCE.md.
//
// DFM (DFM06/09/17) decoder. Air interface: GFSK 2500 baud, Manchester(2)
// line coding, 16-bit header 0x45CF, Hamming(8,4) FEC + block interleaver,
// 280-bit frame (HEAD + CONF + DAT1 + DAT2). Position is binary, degrees*1e7.
//
// Scope: Manchester decode, Hamming(8,4) FEC, frame assembly, cross-frame
// field accumulation, CONF-block serial assembly, position/velocity/
// frame-counter extraction, and NOMINAL-calibration air temperature
// (ratiometric NTC recovery from the CONF analog channels; the per-unit
// factory calibration is never transmitted, so ~+/-0.5 K is the physical
// limit and stratospheric accuracy degrades — see dfm_decoder.cpp).
// Humidity and pressure are not transmitted by the DFM17 and stay NaN.
//
// The DFM telemetry is spread over frames: each frame carries at most two
// DAT channels, and the serial is broadcast on a rotating CONF channel in
// pieces. The decoder therefore keeps cross-frame state — an accumulator
// Telemetry plus the serial-assembly state — and each decode returns the
// accumulated record. The serial is published on the FIRST complete
// assembly (Telemetry::serial_confirmed = false) and marked confirmed once
// a later assembly matches it; a DISAGREEING assembly is positive evidence
// the emitter changed (frequency-reuse relaunch — no retune ever fires) and
// invalidates the ENTIRE accumulator, not just the serial field (see
// invalidateForNewEmitter). With SONDE_DECODER_TRUST_GATES (numeric_profile.h)
// an assembly using a half from a damaged CONF block is published only once
// repeated, and time/position fields pass physics checks on the frame-slot
// clock (see GatedChannel).

#ifndef SONDE_DFM_DECODER_H
#define SONDE_DFM_DECODER_H

#include "numeric_profile.h"
#include "pipeline.h"
#include "types.h"

#include <cstdint>

namespace sonde {

// Nominal NTC resistance->temperature conversion for the DFM air-temperature
// channel: piecewise-linear interpolation in (ln R, 1/T) over the EPCOS/TDK
// B57540 datasheet R/T table, characteristic no. 8402 (R25 = 5 kOhm); end
// segments extrapolate. Defined in dfm_decoder.cpp next to the transcribed
// table; declared here so tests can pin the lookup against the datasheet
// rows directly.
double dfmNtc8402TempC(double r_ohms);

// Observable state of the CONF-structure detector (see handleConf): how the
// serial/generation recognition is progressing and — the point — how much
// corroboration stands behind it. Exposed so callers (and tests) can see
// CONFIDENCE instead of trusting a silent one-frame guess.
//
// All facts here were derived by measurement from this repo's own three
// off-air captures (survey recorded at the detector in dfm_decoder.cpp):
// the CONF channel rotates [0,1,2,X] with X stepping 3,4,5,6,7,8,9,A —
// a 32-frame (~7.2 s) full rotation; channel 9 is an idle slot (payload
// 000000); channel 0xA carries the serial as 0xC-marked 16-bit halves.
struct DFMConfigStatus {
    enum class Stage : uint8_t {
        Surveying = 0,   // no serial slot identified yet
        SlotIdentified,  // serial slot known, no complete serial yet
        SerialAccepted,  // one complete serial decoded (unconfirmed)
        SerialConfirmed, // a later assembly matched the accepted serial
    };
    Stage stage = Stage::Surveying;
    uint8_t serial_slot = 0;   // CONF channel the serial rides on (0 = none)
    uint8_t idle_slot = 0;     // observed idle slot (0 = none)
    uint8_t idle_marker = 0;   // idle word's leading nibble (generation tag),
                               // CORROBORATED value only: on an established
                               // detector a changed marker needs a repeat
                               // before it takes effect (see handleConf)
    // A marker change sighted ONCE on the established idle slot, awaiting its
    // corroborating repeat. Exposed so tests can see the hold happening —
    // 0 is a valid candidate value, hence the separate held flag.
    uint8_t idle_marker_candidate = 0;
    bool idle_marker_candidate_held = false;
    bool legacy_serial = false; // 24-bit direct serial (DFM-06 family format)
    bool generation_corroborated = false; // a subtype has been asserted
    // Corroboration counters — the honest "how sure" numbers:
    uint16_t idle_sightings = 0;        // visits of the identified idle slot
    uint16_t serial_assemblies = 0;     // complete serial values decoded
    uint16_t serial_corroborations = 0; // consecutive assemblies agreeing
                                        // with the accepted serial (1 = only
                                        // the first assembly itself)
    // Rotation-period measurement (idle-slot visit to idle-slot visit, in
    // frame slots; needs noteFrameSlot plumbed, else stays 0 = unmeasured):
    int64_t cycle_slots = 0;         // last measured idle-to-idle interval
    uint16_t cycle_confirmations = 0; // consecutive equal intervals (1 =
                                      // measured once, never corroborated)
};

class DFMDecoder : public FrameDecoder {
public:
    // Generic: the air interface identifies the DFM family, not the subtype.
    Type type() const override { return Type::DFM; }

    // Snapshot of the CONF-structure detector (see DFMConfigStatus).
    DFMConfigStatus configStatus() const;

    // Input is the 280-bit (35-byte) DFM frame AFTER Manchester decode +
    // Hamming(8,4) correction. For the raw-bit path use decodeBits().
    bool decodeFrame(const uint8_t* bytes, size_t len, Telemetry& out) override;

    // Decode from 280 raw Manchester-coded bits. Performs Manchester decode,
    // Hamming(8,4) error correction, deinterleave, and field extraction.
    // `bits` length must be >= 280; bit values are 0/1. Returns true for a
    // structurally valid frame; `out` receives the cross-frame accumulator
    // (out.serial is empty until the first complete CONF assembly, then
    // carries the serial with out.serial_confirmed tracking repetition).
    bool decodeBits(const uint8_t* bits, size_t len, Telemetry& out);

    // True once both the latitude and longitude DAT channels have been seen,
    // i.e. the accumulated position is real (guards against 0,0 fixes).
    bool hasPosition() const { return seen_lat_ && seen_lon_; }

    // Stamp the frame about to be decoded with its position on the DFM frame
    // grid (one slot = 560 chips at 2500 chips/s = 224 ms), derived by the
    // caller from the receiver's sample counter.
    //
    // This is a clock that KEEPS RUNNING THROUGH FRAMES LOST TO NOISE, which
    // a count of successfully decoded frames cannot — and lossy stretches are
    // exactly where the accumulator tears (see position_epoch_complete). The
    // caller must divide by the CONSTANT nominal chip period, never a
    // per-frame re-locked one: the re-lock walks by ~2e-4 per frame, which
    // integrates to tens of slots over a flight and would silently blow the
    // span budget at weak signal.
    void noteFrameSlot(int64_t slot) {
        frame_slot_ = slot;
        slot_clock_ = true;
    }

    // Forget EVERY piece of cross-frame accumulation: the accepted/confirmed
    // serial, the serial-assembly bookkeeping (idle/serial-slot detector,
    // collected halves, candidates), the subtype, and the position/PTU
    // accumulator.
    // Called on a retune — the next frames belong to a DIFFERENT sonde, and
    // a stale confirmed serial applied to the new sonde's coordinates would
    // poison the SondeHub database. Assigning a fresh instance provably
    // clears every member (nothing can be forgotten when fields are added).
    void reset() { *this = DFMDecoder{}; }

private:
    // Extended Hamming(8,4): correct a single-bit error in an 8-bit codeword,
    // returning the 4 data bits, or -1 if uncorrectable (>=2 errors).
    static int hamming84(const uint8_t codeBits[8], uint8_t dataNibble[4]);

    // Header check + block FEC + field extraction on a 280-bit frame,
    // updating the cross-frame state and copying the accumulator into `out`.
    bool processFrame(const uint8_t* frameBits, Telemetry& out);
    // One decoded CONF block (7 nibbles: channel id + 24-bit payload).
    void handleConf(const uint8_t nibbles[7]);
    // Positive evidence the emitter changed, from either of two independent
    // detectors: a completed serial assembly DISAGREED with the accepted
    // serial (handleConf), or a CONFIRMED sonde-clock relocation beyond
    // kEmitterGapMaxMs (applyDat case 8 — the clock is real GPS UTC and
    // cannot jump, so a corroborated discontinuity larger than the tolerated
    // fade margin means a relaunch on the same frequency; no retune ever
    // fires there, so reset() never runs). Either
    // could also be a residual FEC miscorrection that slipped both gates'
    // corroboration. Either way nothing accumulated under the old emitter
    // may survive, not even for one frame:
    // not the position (the new unit's coordinates must never be emitted
    // under the old unit's serial or vice versa), not the PTU, not the
    // subtype, not the CONF channel bookkeeping, and above all not the
    // confirmation. Wipes the whole decoder; the caller re-seeds only facts
    // carried by the CURRENT frame (the serial channel it just decoded on).
    void invalidateForNewEmitter() {
#if SONDE_DECODER_TRUST_GATES
        // The frame-slot clock is the receiver's, not the emitter's: keep it
        // across the wipe so the trust gates of THIS frame's remaining
        // blocks see the true grid (a zeroed slot would make the next value
        // look minutes away and corroborate anything).
        const int64_t slot = frame_slot_;
        const bool clock = slot_clock_;
        *this = DFMDecoder{};
        frame_slot_ = slot;
        slot_clock_ = clock;
#else
        *this = DFMDecoder{};
#endif
    }
    // One decoded DAT block (12 data nibbles + channel-type nibble).
    void applyDat(const uint8_t nibbles[13]);
    // Continuity gate for one position coordinate: large jumps are held as a
    // pending candidate until the channel's next update confirms them.
    static bool positionStepOk(double v, bool seen, double current,
                               double& pending, bool& pendingHave);

    // --- Trust gates (SONDE_DECODER_TRUST_GATES).
    // Every Hamming(8,4) codeword hit by 3 bit errors
    // is "corrected" into a wrong nibble that looks like a 1-error fix, and
    // the decoder's correction-count gates cannot see it (measured: wrong
    // DAT fields at 1 of 33 codewords corrected). The fields that reach a
    // public archive are therefore checked against PHYSICS on the frame-slot
    // clock (noteFrameSlot) rather than against the FEC alone:
    //   - a coordinate / altitude / ms-of-minute must be consistent with the
    //     last applied value of the same channel, given the slots elapsed;
    //   - an inconsistent value on a corroborated channel is held and applied
    //     only when the next value agrees with it (a miscorrection never
    //     repeats); on a not-yet-corroborated channel the newest value wins;
    //   - position_epoch_complete additionally needs every one of date, time,
    //     lat, lon and alt corroborated by two consistent values.
    // Without a slot clock (callers that never stamp frames) these gates stay
    // off and the ungated behaviour applies.
    struct GatedChannel {
        bool have = false;       // reference value present
        bool confirmed = false;  // reference agreed with its predecessor
        bool cand = false;       // inconsistent value held for a repeat
        double ref = 0.0;
        double ref_rate = 0.0;   // sonde-reported rate at the reference
                                 // (horizontal speed m/s, or climb m/s)
        double cand_value = 0.0;
        double cand_rate = 0.0;
        int64_t ref_slot = 0;
        int64_t cand_slot = 0;
        uint16_t whole = 0;      // time: consecutive corroborated whole-second
                                 // words (the unit's granularity, learned)
    };
    enum class GateKind : uint8_t { Lat, Lon, Alt, TimeMs };
    bool gatesActive() const;
    // Returns true when `v` (with its sonde-reported `rate`) may be applied;
    // updates `g`.
    bool gateStep(GatedChannel& g, double v, double rate, GateKind kind);
    bool gateConsistent(const GatedChannel& g, double v, double ref,
                        double refRate, int64_t refSlot, GateKind kind) const;
    void resetSerialHalves() { half_mask_ = 0; }

    // --- Cross-frame CONF / serial-assembly state ---
    //
    // CONF-structure detector (derivation measured
    // from this repo's own captures — see the survey at handleConf). The
    // serial slot is identified from two independent observables, each with
    // its own corroboration path:
    //   (1) the idle slot: the rotation's empty broadcast slot (payload low
    //       20 bits zero); the serial rides the NEXT slot of the rotation
    //       (measured: idle 9 -> serial 0xA on every capture on file);
    //   (2) the serial word structure itself: a 0xC-marked half-word on a
    //       high slot (measured: only the true serial slot ever carries it).
    // A single conflicting sighting of either observable is absorbed once
    // the detector is established (FEC-miscorrected channel ids are a
    // measured reality); corroboration by repetition moves it.
    uint8_t  idle_ch_ = 0;        // identified idle slot (0 = none; >= 5)
    uint8_t  idle_marker_ = 0;    // idle word's leading nibble: 0 on every
                                  // measured 32-bit-serial unit; nonzero
                                  // selects the legacy 24-bit serial format.
                                  // This is the CORROBORATED marker: because
                                  // it alone flips the serial INTERPRETATION
                                  // (and a flipped interpretation misreads
                                  // the next genuine serial word, whose
                                  // disagreement then wipes a confirmed
                                  // identity), a change on an established
                                  // detector is held in marker_cand_ until
                                  // an idle sighting repeats it. Only a
                                  // bootstrap (fresh detector — nothing
                                  // accumulated to lose) adopts on sight.
    uint8_t  marker_cand_ = 0;    // marker change seen once on the
                                  // established idle slot, awaiting its
                                  // corroborating repeat (see the held flag:
                                  // 0 is itself a valid candidate value)
    bool     marker_cand_held_ = false;
    uint8_t  idle_cand_ch_ = 0;   // conflicting idle-slot sighting awaiting
                                  // a corroborating repeat (0 = none)
    uint8_t  idle_cand_marker_ = 0; // marker that conflicting sighting
                                  // carried: adopted on the re-point only if
                                  // the corroborating repeat agrees on it
                                  // too, else the marker fails safe to 0
    uint8_t  struct_ch_ = 0;      // slot established (by adjacency agreement
                                  // or repetition) as carrying 0xC half-words
    uint8_t  struct_cand_ = 0;    // structural candidate awaiting its repeat
    // Confidence counters (surfaced via configStatus):
    uint16_t idle_visits_ = 0;    // sightings of the identified idle slot
    uint16_t assemblies_ = 0;     // complete serial values decoded
    uint16_t assemblies_agree_ = 0; // consecutive assemblies agreeing with
                                    // the accepted serial
    // Rotation-period measurement, idle visit to idle visit on the
    // frame-slot clock (noteFrameSlot): INT64_MIN = no visit measured yet.
    int64_t  idle_seen_slot_ = INT64_MIN;
    int64_t  cycle_slots_ = 0;
    uint16_t cycle_confirms_ = 0;
    uint8_t  sn_ch_ = 0;          // channel currently carrying the serial
    uint16_t half_[2] = {0, 0};   // 32-bit serial halves (0 = high, 1 = low)
    uint8_t  half_mask_ = 0;      // which halves are collected
    uint32_t sn32_cand_ = 0;      // last assembled 32-bit serial candidate
    bool     sn32_have_ = false;
    uint32_t sn24_prev_ = 0;      // previous 24-bit (older-family) candidate
    bool     seen_lat_ = false;
    bool     seen_lon_ = false;
    // Epoch tag per position channel: the value accum_.timestamp_utc_ms held
    // when DAT channel 2 / 3 / 4 was last APPLIED. One DFM fix is spread over
    // several frames — the UTC channel (1) lands first and lat (2), lon (3),
    // alt (4) follow over the next ~0.4 s — so a record emitted between them
    // pairs a FRESH timestamp with a STALE position. Comparing these against
    // the current timestamp tells the consumer whether the record is a
    // single-epoch snapshot; they self-invalidate when the clock advances, so
    // nothing has to clear them. Tagged on APPLY, not on value-change: a fix
    // that repeats a coordinate exactly is still a refresh.
    int64_t  lat_epoch_ms_ = 0;
    int64_t  lon_epoch_ms_ = 0;
    int64_t  alt_epoch_ms_ = 0;
    // The SECOND direction of the same tear, and the one the epoch tags above
    // cannot see. They catch a position OLDER than the timestamp. When the UTC
    // channel itself is lost, the clock STOPS while lat/lon/alt keep landing —
    // the next fix gets tagged with the stale timestamp and reads as complete
    // while actually describing the following second. Measured on 7 flights
    // and 6 releases at ~0.7-1.7% of otherwise-passing frames; invisible while
    // the sonde drifts slowly, ~30 m of error under fast descent.
    //
    // The cure is a bound on how long ONE fix may take to assemble: the slot
    // in which each channel last landed, versus the slot the clock last
    // advanced in. Deliberately NOT a speed/altitude/rate test — a jet stream
    // cannot trip a bound on assembly duration. INT64_MIN = never seen, which
    // can never satisfy the span test.
    int64_t  frame_slot_ = 0;
    int64_t  time_slot_  = INT64_MIN;
    int64_t  lat_slot_   = INT64_MIN;
    int64_t  lon_slot_   = INT64_MIN;
    int64_t  alt_slot_   = INT64_MIN;
    // Position-continuity candidates (jumped fixes awaiting confirmation).
    double   pend_lat_ = 0.0;
    double   pend_lon_ = 0.0;
    bool     pend_lat_have_ = false;
    bool     pend_lon_have_ = false;
    // --- CONF analog measurement state (nominal NTC temperature) ---
    // Latest counts of the thermistor (CONF ch 0) and the two reference
    // channels (ch 3 offset, ch 4 scale); see handleConf for the ratiometric
    // conversion and its provenance. Reset with the rest of the accumulator
    // on retune/new-emitter so one unit's references can never convert
    // another unit's thermistor count.
    double   f_therm_ = 0.0;
    double   f_ref_off_ = 0.0;
    double   f_ref_scale_ = 0.0;
    bool     have_therm_ = false;
    bool     have_ref_off_ = false;
    bool     have_ref_scale_ = false;
    // Frame slot each of the three was last MEASURED in. The trio can never
    // arrive together — the CONF block carries one analog channel per frame,
    // and measured on a real capture the thermistor lands about once a second
    // while the two references land every 7-10 s. So a same-instant rule would
    // emit almost nothing; what is needed is a bound on how STALE each input
    // may be, and the two kinds of input earn very different bounds:
    //
    //   the thermistor is the signal. It tracks air temperature, so at a 5 m/s
    //   ascent through a 6.5 K/km lapse it moves ~0.03 K/s and a stale count is
    //   a wrong temperature reported as a fresh one.
    //
    //   the references are near-constant. Over 30 s of real capture they held
    //   to ~5 ppm (ref_offset 102.7075/102.7070, ref_scale 1661.883/1661.875),
    //   which is under a millikelvin. They may drift over a full ascent as the
    //   board cools, hence a bound rather than none at all.
    //
    // INT64_MIN = never measured, which can never satisfy the bound.
    int64_t  therm_slot_     = INT64_MIN;
    int64_t  ref_off_slot_   = INT64_MIN;
    int64_t  ref_scale_slot_ = INT64_MIN;
    // --- UTC assembly state (DAT channels 8 = date, 1 = ms-of-minute) ---
    int64_t  minute_base_ms_ = 0; // epoch ms at the start of the broadcast
                                  // UTC minute (valid iff have_date_)
    bool     have_date_ = false;
    int32_t  last_min_ms_ = -1;   // last ms-of-minute seen since the date
                                  // refresh (-1 = none), for minute-rollover
                                  // carry between date-channel visits
    // Date-continuity candidate: an epoch base that jumped further than the
    // step bound from the running clock, held until the next date frame
    // confirms it (the positionStepOk pattern applied to the clock — see
    // applyDat case 8). Reset with everything else on retune/new-emitter.
    int64_t  pend_date_base_ = 0;
    bool     pend_date_have_ = false;
    // Trust-gate state (see GatedChannel): reset with everything else.
    bool         slot_clock_ = false;  // noteFrameSlot has stamped a frame
#if SONDE_DECODER_TRUST_GATES
    bool         serial_trust_ = true; // this frame's CONF may feed the serial
    uint8_t      half_trust_ = 0;      // collected halves from trusted blocks
    bool         date_confirmed_ = false; // minute base agreed with a 2nd word
    bool         hidden_have_ = false; // assembly with an untrusted half,
    uint32_t     hidden_sn_ = 0;       // published only once repeated
#endif
    GatedChannel g_lat_, g_lon_, g_alt_, g_time_;
    Telemetry accum_;             // fields + accepted serial persist here
};

} // namespace sonde

#endif // SONDE_DFM_DECODER_H
