// SPDX-License-Identifier: Apache-2.0
//
// Copyright (c) 2026 Clive Blackledge
//
// Not derived from any GPL-licensed source. See LICENSE and PROVENANCE.md.
//
// M10 / M20 (Meteomodem) decoder. Air interface: GFSK at ~9616 (M10) / 9600
// (M20) chips per second with biphase-mark line coding (2 chips per data bit,
// so the data rate is half the chip rate), no FEC, proprietary 16-bit linear
// checksum (checkM10). Frames are 101 bytes (M10) / 70 bytes (M20). Position
// is binary, big-endian.
//
// Because the frame check is GF(2)-linear, this decoder also implements
// receiver-side single-byte error correction over it (the air interface has
// none): a frame failing validation gets one syndrome-guided repair attempt,
// applied only when the repair is provably the UNIQUE single-byte explanation
// of the syndrome, the repaired frame passes every gate a clean frame must
// pass, AND the repaired frame's position/altitude/time are a plausible step
// from the last CLEAN accepted frame (the cross-frame continuity gate — a
// repair may confirm the track, never invent it). See the honesty notes in
// m10_decoder.cpp.

#ifndef SONDE_M10_DECODER_H
#define SONDE_M10_DECODER_H

#include "pipeline.h"
#include "types.h"

#include <cstdint>

namespace sonde {

class M10Decoder : public FrameDecoder {
public:
    Type type() const override { return Type::M10; }

    // Longest frame this decoder handles (M10, 101 bytes; M20 frames are 70).
    static constexpr size_t kMaxFrameLen = 101;

    // Decode a 101-byte M10 / 70-byte M20 frame (after biphase-mark decode).
    // Validates the checkM10 checksum and extracts position/velocity/time/serial.
    //
    // On success the emitted Telemetry carries frame_corrected /
    // correction_offset (whether a single-byte repair was applied and where)
    // and raw_frame_hex = the frame bytes AS RECEIVED (pre-repair), so a
    // capture can replay the validation/repair decision offline. A frame that
    // fails its checksum and cannot be accepted is retained for capture via
    // lastFailedFrame() below.
    //
    // Repaired frames additionally pass a CROSS-FRAME CONTINUITY GATE: their
    // position/altitude/time must be a physically plausible step from the
    // last clean accepted frame, otherwise the repair is discarded (returns
    // false). See "Cross-frame continuity gate" in m10_decoder.cpp.
    bool decodeFrame(const uint8_t* bytes, size_t len, Telemetry& out) override;

    // Clear ALL cross-frame state: the continuity reference and the retained
    // failed frame. The pipeline treats a listen-frequency change as a new
    // signal and resets decoder cross-frame state so nothing learned from the
    // previous sonde can be stamped onto the new one — this decoder now HAS
    // such state, so the demod owner should call this from that reset path.
    // (A stale reference is only ever conservative — its serial no longer
    // matches, so repairs are refused until a clean frame from the new sonde
    // re-establishes it — but clearing removes even that window.)
    void reset();

    // Biphase-mark cell decode: each data bit occupies two chips (a level
    // transition opens every cell; a mid-cell transition encodes 1), so
    // data bit i = rawChips[2i] XOR rawChips[2i+1] — immune to polarity
    // inversion. `rawChips` must hold 2*nDataBits chips starting at the first
    // chip of cell 0; decoded bits are packed MSB-first into `outBytes`
    // (caller-owned, ceil(nDataBits/8) bytes).
    static void biphaseDecode(const uint8_t* rawChips, size_t nDataBits,
                              uint8_t* outBytes);

    // The proprietary 16-bit checksum over frame[0..len-1] (init 0).
    // Table-driven GF(2) linear-machine form; see the implementation.
    static uint16_t checkM10(const uint8_t* frame, int len);

    // Attempt to explain a failing frame (data span + trailing 2-byte check,
    // len in [4, 101]) as ONE corrupted byte. On a unique explanation the
    // repaired frame is written to `repaired` (caller-owned, >= len bytes)
    // and the repaired byte's offset is returned — which may be len-2/len-1
    // when the stored check value itself took the hit. Returns -1 when no
    // single-byte error yields this syndrome or several do (ambiguity is
    // refused, never guessed). This is the bare mechanism; decodeFrame adds
    // the trust-policy gates around it. Validated against synthetic errors
    // only — the project has no real M10/M20 error captures (see the
    // honesty note in m10_decoder.cpp).
    static int correctSingleByteError(const uint8_t* frame, size_t len,
                                      uint8_t* repaired);

    // Measured properties of the syndrome map (built for the longest span,
    // 99 data bytes + 2 check bytes = 25755 candidate single-byte errors).
    // Exposed so tests pin the measured collision numbers instead of anyone
    // assuming uniqueness.
    struct CorrectionStats {
        uint32_t candidates = 0;           // (position, pattern) pairs
        uint32_t undetectable = 0;         // syndrome 0: checksum-invisible
        uint32_t unique_syndromes = 0;     // exactly one cause: correctable
        uint32_t ambiguous_syndromes = 0;  // >= 2 causes: refused
        uint32_t ambiguous_candidates = 0; // candidates inside those groups
    };
    static CorrectionStats correctionStats();

    // True iff the most recent successful decodeFrame accepted a repaired
    // frame (single-byte correction applied). Such telemetry deliberately
    // carries serial_confirmed == false, and the same fact is copied onto the
    // emitted Telemetry (frame_corrected / correction_offset) so it survives
    // into the C ABI and capture files.
    bool lastFrameCorrected() const { return last_frame_corrected_; }
    // Frame offset of the repaired byte for that decode, -1 if none.
    int lastCorrectionOffset() const { return last_correction_offset_; }

    // ------------------------------------------------------------------
    // Failed-frame surfacing (for the development capture)
    // ------------------------------------------------------------------
    // The corrector's field validation is blocked on real M10/M20 error
    // captures, and a decodeFrame that simply returns false discards exactly
    // those frames. So: whenever decodeFrame returns false because the
    // CHECKSUM FAILED and no accepted repair rescued the frame, the received
    // frame is retained here for the demod layer to emit for capture.
    //
    // Usage (demod side): after a decodeFrame call that returned false, read
    // lastFailedFrame(); frame_len != 0 means the call left a checksum-failed
    // frame. The record is overwritten by the NEXT decodeFrame call on this
    // decoder — copy it out before decoding again. frame_len == 0 means the
    // most recent call left nothing: it succeeded, or it failed for a
    // non-checksum reason (null/short buffer, len > kMaxFrameLen, or a
    // checksum-VALID frame whose fields failed plausibility — those are not
    // corruption evidence and are deliberately not retained).

    // Why the retained checksum-failed frame was not accepted.
    enum class RepairOutcome : uint8_t {
        NotAttempted,   // geometry gate: the buffer is not an exact-length,
                        // known-type frame shape, so no repair was tried
        NoUniqueRepair, // no single-byte error explains the syndrome, or
                        // several do (ambiguity is refused, never guessed)
        RepairRefused,  // a unique repair existed but a trust gate rejected
                        // it: byte-0/1 target, failed re-validation or field
                        // parse, or the cross-frame continuity gate
    };

    struct FailedFrame {
        size_t   frame_len = 0;            // 0 = no failed frame retained
        uint8_t  frame[kMaxFrameLen] = {}; // bytes AS RECEIVED (never repaired)
        uint16_t computed_check = 0;       // checkM10 over frame[0..len-3]
        uint16_t stored_check = 0;         // big-endian trailer bytes
        RepairOutcome repair = RepairOutcome::NotAttempted;
        // Offset the unique repair candidate pointed at when one existed and
        // was refused by a gate (RepairRefused); -1 otherwise.
        int      refused_repair_offset = -1;
    };

    // State of the most recent decodeFrame call; see the block comment above.
    const FailedFrame& lastFailedFrame() const { return last_failed_; }

private:
    bool last_frame_corrected_ = false;
    int last_correction_offset_ = -1;
    FailedFrame last_failed_;

    // Continuity reference: the last CLEAN accepted frame that carried a
    // finite position and a frame-borne timestamp. Repaired frames are
    // checked against it and NEVER update it (see the design note in
    // m10_decoder.cpp).
    struct TrackRef {
        bool        valid = false;
        Type        type = Type::Unknown;
        std::string serial;
        double      latitude_deg = 0.0;
        double      longitude_deg = 0.0;
        double      altitude_meters = 0.0;
        int64_t     timestamp_utc_ms = 0;
    };
    TrackRef track_ref_;

    // True iff `t` (parsed from a REPAIRED frame) is a plausible step from
    // track_ref_; implementation and thresholds in m10_decoder.cpp.
    bool repairPassesContinuity(const Telemetry& t) const;

    // Parse M10 (type bytes 0x9F/0x8F: fraction-of-circle lat/lon, GPS
    // week/TOW) GPS fields. Returns true on a sane fix; frames whose
    // satellites-used count is zero are rejected (the transmitter fills the
    // position fields with receiver power-up defaults when unfixed).
    bool parseM10(const uint8_t* frame, size_t len, Telemetry& out);
    // Parse M10+ (type byte 0xAF, different GNSS module: 1e-6-degree lat/lon,
    // UTC clock+date, other offsets) GPS fields.
    bool parseM10Plus(const uint8_t* frame, size_t len, Telemetry& out);
    // Parse M20 (type byte 0x20) GPS fields.
    bool parseM20(const uint8_t* frame, size_t len, Telemetry& out);
};

} // namespace sonde

#endif // SONDE_M10_DECODER_H
