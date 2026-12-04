// SPDX-License-Identifier: Apache-2.0
//
// Copyright (c) 2026 Clive Blackledge
//
// Not derived from any GPL-licensed source. See LICENSE and PROVENANCE.md.
//
// RS41 frame decoder: takes raw 320/518-byte frame bytes (as delivered off the
// air, still whitened) and produces Telemetry. Owns de-whitening, RS error
// correction, per-packet CRC validation, and field extraction.
//
// Operates at the frame boundary — the demod/clock-recovery/header-detect step
// hands complete frame byte arrays here.

#ifndef SONDE_RS41_DECODER_H
#define SONDE_RS41_DECODER_H

#include "pipeline.h"          // FrameDecoder interface
#include "rs41_calibration.h"
#include "types.h"

#include <string>

namespace sonde {

// Stateless confidence report for one RS41 timing hypothesis. Packet CRCs
// deliberately stay separate: the early FRAME packet can validate while a
// slightly wrong symbol clock corrupts GPS3 near the frame tail.
struct RS41FrameQuality {
    bool rs_correctable = false;
    bool frame_crc_ok = false;
    bool ptu_crc_ok = false;
    bool gps1_crc_ok = false;
    bool gps2_crc_ok = false;
    bool gps3_crc_ok = false;
    bool tail_crc_ok = false;

    bool positionEpochComplete() const {
        return frame_crc_ok && gps1_crc_ok && gps3_crc_ok;
    }

    int validPacketCount() const {
        return static_cast<int>(frame_crc_ok) + static_cast<int>(ptu_crc_ok) +
               static_cast<int>(gps1_crc_ok) + static_cast<int>(gps2_crc_ok) +
               static_cast<int>(gps3_crc_ok) + static_cast<int>(tail_crc_ok);
    }

    int validLatePacketCount() const {
        return static_cast<int>(gps1_crc_ok) + static_cast<int>(gps2_crc_ok) +
               static_cast<int>(gps3_crc_ok) + static_cast<int>(tail_crc_ok);
    }
};

class RS41Decoder : public FrameDecoder {
public:
    Type type() const override { return Type::RS41; }

    // Decode one raw (whitened) frame. `bytes`/`len` is the full frame
    // including the 8-byte header (len == 320 or 518). Performs de-whitening,
    // RS error correction, and per-packet CRC; returns true and fills `out`
    // when the early FRAME packet is valid. GPS fields can still be absent,
    // allowing a serial/frame diagnostic during a damaged tail. With
    // SONDE_DECODER_TRUST_GATES a frame RS declared uncorrectable whose
    // identity rests on the FRAME CRC alone (no GPS1+GPS3, serial not seen on
    // a corroborated frame) is withheld: returns false, crc_ok = 0.
    bool decodeFrame(const uint8_t* bytes, size_t len, Telemetry& out) override;

    // Inspect a raw timing candidate without touching calibration, serial
    // identity, or any other cross-frame decoder state. The demodulator uses
    // this to compare all plausible symbol clocks before committing exactly
    // one selected frame through decodeFrame().
    RS41FrameQuality inspectFrame(const uint8_t* bytes, size_t len) const;

    // Convenience: decode a frame that has already been de-whitened and
    // RS-corrected (used by tests + the synthetic generator path).
    // `rsCorrectable` is RS error-correction's verdict on the frame;
    // decodeFrame passes its real one, and the default (true) matches this
    // entry point's contract of an already-corrected frame. It feeds ONLY
    // calibration provenance (see the cal_.ingest call): telemetry
    // extraction and the return value stay governed by the packet CRCs.
    bool parseCorrected(const uint8_t* frame, size_t len, Telemetry& out,
                        bool rsCorrectable = true);

    // Access the accumulated calibration subframes (51 across frames) so the
    // UI can show calibration progress and the physical PTU values once the
    // needed subframes have arrived.
    rs41::CalibrationStore& calibration() { return cal_; }
    const rs41::CalibrationStore& calibration() const { return cal_; }

    // Forget the cross-frame calibration store. Called on a retune: subframes
    // accumulated from the previous sonde must not be mixed with (or used to
    // convert the raw PTU measurements of) a different unit. Everything else
    // in this decoder is per-frame; the serial comes CRC-protected from each
    // frame, so it cannot go stale the way the calibration can.
    //
    // This retune reset is the coarse (frequency-proxy) guard only. The exact
    // guard is the serial KEY on the store (cal_serial_, enforced in
    // parseCorrected): a relaunch that reuses the vacated frequency arrives
    // with no retune at all, and only the per-frame CRC-protected serial can
    // tell the two units apart. Both stay: the retune reset also clears the
    // key, so a fresh frequency always starts from a provably empty store.
    void reset() {
        cal_ = rs41::CalibrationStore{};
        cal_serial_.clear();
        trusted_serial_.clear();
        pending_serial_.clear();
    }

private:
    bool checkPacketCrc(const uint8_t* frame, size_t flen, size_t pos,
                        uint16_t expected_pck) const;
    bool checkPacketTypeCrc(const uint8_t* frame, size_t flen, size_t pos,
                            uint8_t expected_type) const;
    RS41FrameQuality inspectCorrectedFrame(const uint8_t* frame, size_t len,
                                           bool rsCorrectable) const;

    rs41::CalibrationStore cal_; // accumulates across decodeFrame() calls
    // Serial the calibration store belongs to — the store's identity KEY.
    // Empty until the first CRC-valid frame names a serial. A CRC-valid frame
    // naming a DIFFERENT serial discards the store outright (see
    // parseCorrected); calibration from two units is never blended.
    std::string cal_serial_;
    // Identity corroboration (SONDE_DECODER_TRUST_GATES, see parseCorrected):
    // the serial of the last frame whose identity stood on more than one
    // 16-bit CRC, and the serial of the last frame withheld for standing on
    // the FRAME CRC alone (a second sighting corroborates it).
    std::string trusted_serial_;
    std::string pending_serial_;
};

} // namespace sonde

#endif // SONDE_RS41_DECODER_H
