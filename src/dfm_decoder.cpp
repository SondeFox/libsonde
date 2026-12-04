// SPDX-License-Identifier: Apache-2.0
//
// Copyright (c) 2026 Clive Blackledge
//
// Not derived from any GPL-licensed source. See LICENSE and PROVENANCE.md.
//
// Graw DFM (DFM06/09/17) telemetry decoder.
//
// Air interface facts:
//  - 2500 baud GFSK with Manchester(2) line coding (chip pair 01 -> 1,
//    10 -> 0).
//  - 280-bit frame after Manchester decode: HEAD (16 bits, sync word 0x45CF)
//    + CONF (56 bits) + DAT1 (104 bits) + DAT2 (104 bits).
//  - CONF and DAT blocks carry extended Hamming(8,4) codewords
//    [d0 d1 d2 d3 | p0 p1 p2 p3] with p0=d1^d2^d3, p1=d0^d2^d3,
//    p2=d0^d1^d3, p3=d0^d1^d2 (distance 4: corrects 1 bit, detects 2).
//  - Within a block the codewords are bit-interleaved column-wise: bit b of
//    codeword c sits at block position b*W + c, where W is the number of
//    codewords in the block (7 for CONF, 13 for DAT).
//  - Each DAT block ends with a channel-type nibble selecting the meaning of
//    the preceding 48 data bits; position channels carry latitude/longitude
//    as signed 32-bit degrees * 1e7.
//  - UTC is split across two DAT channels: channel 8 packs the calendar
//    date down to the MINUTE into its high 32 bits (year[31:20],
//    month[19:16], day[15:11], hour[10:6], minute[5:0]), and channel 1
//    carries the milliseconds WITHIN that minute in its low 16 bits.
//    Both facts verified empirically on two real off-air captures whose
//    absolute times are known, a descent and a fresh launch from one site on
//    the same day (testdata/dfm_real_iq250k_i16.bin and
//    dfm_real_serial_iq50k_i16.bin are cut from them): in each the channel 8
//    hi32 word unpacks to the date, hour and minute of the capture, and in
//    the first the channel 1 lo16 counts 38000, 39000, 40000 ms in 1 s frame
//    steps.
//  - The date channel's lo16 high byte is the GNSS satellite count, verified
//    against SondeHub's independently decoded `sats` on both captures above
//    (0x13 = 19 on the one, 0x14 = 20 on the other).
//  - On serial-channel-0xA units, CONF channel 5 carries the battery voltage
//    in millivolts in payload bits [19:4] (verified against SondeHub `batt`:
//    0x1503 = 5379 mV vs 5.38 V, tracking the discharge to 0x14FD = 5373 mV
//    vs 5.37 V across the capture).
//  - The CONF block is 7 nibbles: nibble 0 is a channel id (0..15) that the
//    sonde cycles across frames, nibbles 1..6 a 24-bit payload. High channels
//    broadcast configuration, among it the unit serial: older units (DFM-06
//    family) put a 24-bit serial directly in the payload; newer units mark
//    the serial channel with a leading 0xC nibble and send a 32-bit serial as
//    two 16-bit halves selected by the payload's low nibble (0 = high half,
//    1 = low half).

#include "dfm_decoder.h"

#include "civil_time.h"
#include "numeric_profile.h"

#include <cinttypes>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <limits>

namespace sonde {

namespace {

constexpr int kFrameBits = 280;

// FEC-miscorrection gate. Hamming(8,4) has distance 4: it corrects one bit
// per codeword, but a codeword hit by 3+ errors can "correct" into a WRONG
// nibble and still look clean. A frame damaged enough to be miscorrected is
// betrayed by its total correction count: of 33 codewords, a random-but-
// passing codeword draws a correcting syndrome with probability 8/9, so a
// garbage frame that slips through needs ~29 corrections, while a genuine
// frame at usable SNR needs few. Threshold from a measured 30 s field
// capture at ~4 dB C/N (the weakest workably decodable signal): 131 genuine
// frames needed 0..11 corrections (median 1), and the single miscorrected
// frame observed — longitude wrong by 134 degrees, latitude by 0.002 —
// needed 12. Rejecting frames that need more than a third of their
// codewords corrected keeps every genuine frame and drops the poison.
constexpr int kMaxFrameCorrections = 11;

// Per-block trust gate: even inside an accepted frame, a single block can be
// damaged enough that one of its "corrected" codewords was in fact
// miscorrected. On the same benchmark capture every field from a block with
// <= 5 corrections verified correct against the flight track, while both
// blocks seen above that (7 and 9 corrections of 13 codewords) each carried
// a corrupted field (longitude wrong by 134 degrees; speed wrong 40-fold).
// Such a block's fields are withheld from the accumulator; the frame itself
// still counts (the sibling blocks' fields are applied normally).
constexpr int kMaxBlockCorrections = 5;

// Position continuity gate, a second and independent layer: an FEC
// miscorrection that sneaks under the correction gate shows up as a wild
// single-frame position jump. A sonde moves well under 0.002 deg between
// position frames (~2 s), so a fix more than kPosJumpDeg from the
// accumulated one is held as a candidate and only applied when the next
// update of the same channel lands within kPosConfirmDeg of it — a genuine
// relocation (retune to another unit, reacquisition after a long gap)
// confirms on the very next position frame, a miscorrection never repeats.
constexpr double kPosJumpDeg = 0.05;
constexpr double kPosConfirmDeg = 0.01;

// Physical-plausibility gate for the altitude/climb channel. Latitude and
// longitude were already protected against residual FEC miscorrections by
// positionStepOk; altitude simply lacked the equivalent guard, and a real
// whole-flight capture showed the consequence: ~0.07% of frames carried an
// altitude of ~21,000 km (with correct lat/lon on the same frame), putting
// the sonde "in high orbit". Root cause, confirmed against the raw channel
// dumps of the same flight: a DATE-channel block (channel 8) whose channel
// nibble was miscorrected to 4 — its packed-date hi32 (year 2026 << 20 ~
// 2.12e9) then reads as 21,000 km * 100, and its lo16 as a +51.2 m/s climb.
// A balloon-borne radiosonde is physically bounded: SondeHub itself rejects
// alt > 50 km and no sounding balloon survives past ~40 km, so [-500 m,
// 50 km] loses nothing real. Climb is asymmetric: buoyant ascent tops out
// around 10 m/s (25 leaves generous margin), while an early post-burst
// free-fall in thin air can briefly reach many tens of m/s downward, so the
// descent bound stays at 100 m/s. A forged upward climb of +51.2 m/s is
// impossible and must be rejected even when it arrives next to an in-range
// altitude.
constexpr double kMinAltitudeMeters = -500.0;
constexpr double kMaxAltitudeMeters = 50000.0;
constexpr double kMaxAscentMps = 25.0;
constexpr double kMaxDescentMps = 100.0;

// UTC time-of-minute sanity: channel 1's low 16 bits count milliseconds
// within the current minute, so any value >= 60000 is corrupt.
constexpr uint16_t kMaxMsOfMinute = 59999;

// Minute-rollover hysteresis for the time channel (applyDat case 1). A
// genuine wrap is a ~full-minute decrease (59xxx -> 0xxx between ~1 s frame
// steps); a SMALL decrease is a corrupt-but-in-range ms word (a residual FEC
// miscorrection in the low bits), and treating it as a wrap falsely advances
// the running base by +60 s. Requiring the decrease to exceed half a minute
// separates the two cleanly: no genuine 1-2 s frame cadence ever wraps by
// less, and no small corruption ever reaches the threshold.
constexpr int32_t kMinuteWrapHysteresisMs = 30000;

// Date-continuity step bound (the positionStepOk idea applied to the clock;
// see applyDat case 8). A date word can pass Hamming FEC *miscorrected* and
// still satisfy every per-field range gate while carrying a wrong hour: a
// real whole-flight capture had 15 of 38,385 frames
// (~0.04%) whose decoded datetime was off by HOURS (+4 h, -2 h 16 m) next to
// a correct position — inside SondeHub's 48 h acceptance window, so they
// would have uploaded with a forged timestamp. The sonde clock is monotone
// and slow: between date-channel visits (~5-10 s, at most ~1 min of drift on
// the running base, which the time channel's rollover carry keeps current) a
// genuine date lands within seconds of the accumulated clock, and a short
// fade leaves the base stale by at most the fade length. Five minutes covers
// both with a wide margin yet is orders of magnitude below the hour-scale
// forgeries, which are held on first sight; a LONG genuine gap (retune-free
// reacquisition) confirms on the very next date frame seconds later, while a
// one-off miscorrection never repeats.
constexpr int64_t kDateStepMaxMs = 5 * 60 * 1000;

// Emitter-identity gap bound (applyDat case 8, relocation-confirmed arm).
// DELIBERATELY DECOUPLED from kDateStepMaxMs above, whose job is date
// CONTINUITY — holding, and dropping when uncorroborated, the hour-scale
// miscorrected date words — and which keeps doing exactly that. This bound
// answers a different question: once a clock relocation IS corroborated (two
// date words agree, so the relocated clock is genuine), how much unaccounted
// GPS time may pass before the accumulated identity — above all a CONFIRMED
// serial — can no longer be trusted to belong to the same emitter? This is
// a CHOSEN operational margin: 10 minutes of tolerated fade before a
// sonde must re-send its serial in order to resume uploading. It sits far
// below the hours that lie between two launches on one frequency, the case
// it defends against (see the relocation-confirmed arm), and above the
// largest within-flight reception gap seen in a full day of recorded
// flights: 276 s (4.60 min).
//
// That 276 s is the scope of ONE day, NOT a universal ceiling — do not read
// it as "no genuine flight ever fades longer". A genuine within-flight fade
// of about half an hour, through burst descent, has been recorded: well
// past this bound. So
// this bound WILL occasionally fire on a real sonde reappearing after a deep
// fade, and that is accepted: the cost is bounded and cheap — the sonde
// re-confirms its serial over the next assembly cycle (~10-40 s) during
// which its records carry a blank serial and are correctly skipped by the
// uploader — whereas the cost of a miss is permanent pollution of a public
// database under another sonde's serial.
constexpr int64_t kEmitterGapMaxMs = 10 * 60 * 1000;

// ---------------------------------------------------------------------------
// Nominal air temperature (NTC thermistor, ratiometric measurement).
//
// Provenance of every constant below — clean-room, three sources only:
//  (a) EPCOS/TDK B57540 NTC datasheet (the sensor the DFM family carries),
//      R/T characteristic no. 8402 (B57540G0502*, R25 = 5 kOhm): the
//      manufacturer's published Rnom-vs-T table, transcribed verbatim into
//      kNtcRt8402 below.
//  (b) Our OWN empirical reverse-engineering of the CONF analog channels,
//      calibrated and validated against SondeHub's independently decoded
//      `temp` archive (details at the decode site in handleConf).
//  (c) Textbook methods: standard ratiometric resistance recovery (ratio
//      the sensor channel against reference-resistor channels so the
//      unknown count-to-ohms gain cancels), and piecewise-linear
//      interpolation of the R/T table in (ln R, 1/T) coordinates — the
//      coordinates in which an NTC curve is locally straight, so segment
//      error at the 5 K table pitch is in the millikelvin range.
//
// A single-beta equation shows the classic cold deviation: on two full
// flights (77k frames, +27..-64 C) its residual vs the SondeHub archive
// grows from ~0 near the surface to +3.3 K at -61 C, matching the
// datasheet's own table-vs-beta divergence (+4.1 K at -55 C). The table IS
// the sensor; there is no beta fallback — outside
// the transcribed range the end segments extrapolate (below -55 C that is
// the sensor's own published local slope at its coldest row, and the
// physical envelope below bounds how far that can be pushed).
//
// EPCOS/TDK B57540 datasheet, "R/T characteristics", R/T No. 8402
// (B0/100 = 3450 K, R25 = 5000 Ohm): T in C, Rnom in Ohm, rows -55..+65 C
// (the flight-relevant span; the sensor's rated envelope below caps what
// can ever be emitted, so hotter rows are unreachable).
struct NtcRtPoint {
    double t_c;
    double r_ohms;
};
constexpr NtcRtPoint kNtcRt8402[] = {
    {-55.0, 259960.0}, {-50.0, 189950.0}, {-45.0, 140350.0},
    {-40.0, 104800.0}, {-35.0, 79044.0},  {-30.0, 60186.0},
    {-25.0, 46242.0},  {-20.0, 35834.0},  {-15.0, 27996.0},
    {-10.0, 22043.0},  {-5.0, 17485.0},   {0.0, 13968.0},
    {5.0, 11234.0},    {10.0, 9094.0},    {15.0, 7407.0},
    {20.0, 6068.0},    {25.0, 5000.0},    {30.0, 4142.0},
    {35.0, 3450.0},    {40.0, 2887.0},    {45.0, 2428.0},
    {50.0, 2051.0},    {55.0, 1741.0},    {60.0, 1484.0},
    {65.0, 1270.0},
};
constexpr int kNtcRtCount = int(sizeof(kNtcRt8402) / sizeof(kNtcRt8402[0]));

// Scale calibration resistance for the ratiometric recovery
//   R = (f_therm - f_offset) / f_scale * kThermScaleOhms.
// Determined EMPIRICALLY (b): fitted for the table conversion on two
// full ground-truth flights (~75k matched SondeHub archive points
// spanning +27..-64 C).
//
// Clean-room note: this scale (and the shunt below) was fitted so our
// output reproduces PHYSICAL AIR TEMPERATURE (SondeHub's `temp` used as a
// real-world reference, the way its `lat`/`alt`/`sats` cross-check the
// rest of this decoder). Temperature is a factual measurement, not
// copyrightable expression, and the curve is the manufacturer's datasheet
// table above — no GPL decoder source was read or consulted to obtain
// these numbers. It is ~1.54x the nominally-documented 220 kOhm reference,
// most likely because it also absorbs an unresolved factor of the CONF
// count encoding; if that factor is ever derived from the encoding/
// hardware alone, this constant should be re-expressed in those terms and
// SondeHub demoted to after-the-fact validation only.
constexpr double kThermScaleOhms = 332000.0;
// No shunt-equivalent correction (R_eff = R*S/(R+S)) is applied: against
// operational 1 Hz soundings such a term IS the disagreement. Any real
// leakage is >= 40 MOhm, worth <= 0.25 K at -70 C. See
// dfm17_temperature.c / dfm17_validation_method.md (CC0).
// Physical envelope (rated sensor range): a computed value outside it
// means a corrupt count somewhere in the ratio; nothing is written.
constexpr double kMinTempC = -95.0;
constexpr double kMaxTempC = 60.0;

// How stale each input of the ratiometric trio may be, in frame slots (one
// slot = 560 chips at 2500 chips/s = 224 ms). Budgets differ by an order of
// magnitude because the inputs do:
//
//   THERMISTOR (ch 0) is the signal. Measured on a real capture it arrives
//   about once a second. At a 5 m/s ascent through a 6.5 K/km lapse the air
//   moves ~0.03 K/s, so a stale count is a wrong temperature wearing a fresh
//   timestamp. 18 slots ~ 4.0 s caps that at ~0.13 K, while still riding out
//   the multi-second dropouts a fading link actually produces — a tighter
//   bound would suppress good data more often than it would catch bad.
//
//   REFERENCES (ch 3 offset, ch 4 scale) are near-constant and arrive far more
//   rarely: 7-10 s apart on the same capture, and holding to ~5 ppm across it
//   (well under a millikelvin). Bounding them at the thermistor's budget would
//   throw away almost every temperature, since the trio can then never be
//   simultaneously fresh. 450 slots ~ 100 s is a guard against a reference
//   frozen since launch, not a freshness requirement.
constexpr int64_t kThermMaxStaleSlots = 18;   // ~4.0 s
constexpr int64_t kRefMaxStaleSlots   = 450;  // ~100 s

#if SONDE_DECODER_TRUST_GATES
// Trust gates (dfm_decoder.h GatedChannel). Measured on this repo's synthetic
// C/N sweeps with a per-codeword ground truth (bench/decoder_quality_bench.cpp):
//
// Serial halves. Every miscorrected serial half that reached the assembly
// came from a CONF block with >= 1 corrected codeword in a frame with >= 6
// corrections, and a single one was published on up to 102 records (one
// 64-frame assembly period) as a wrong serial; genuine halves arrive with a
// clean CONF block in the vast majority of frames (the real iq50k capture:
// 3 of 4 serial frames clean in the reference lane, 4 of 4 in the embedded
// one). A half is TRUSTED only from a correction-free CONF block in a frame
// with at most kSerialFrameMaxCorrections corrections. An assembly with an
// untrusted half is never published on its own: it confirms an accepted
// serial it repeats, or waits hidden until a second assembly repeats it (a
// miscorrection does not repeat), which then publishes it as confirmed. The
// cost is display latency of the FIRST unconfirmed serial at low C/N only;
// confirmation time and frames are unchanged.
constexpr int kSerialFrameMaxCorrections = 4;
// Frame-slot clock: one slot = 560 chips at 2500 chips/s.
constexpr int64_t kSlotMs = 224;
constexpr double kSlotSeconds = 0.224;
// A reference older than this is no reference: the next value restarts the
// channel uncorroborated (60 s; the bounds below would otherwise grow to
// accept anything after a long fade).
constexpr int64_t kGateStaleSlots = 268;
// Time channel: on the real iq50k capture the ms-of-minute word advanced
// 1000 ms per 4 or 5 slots with a residual against slots x 224 ms of at most
// 134 ms (23 consecutive words). 500 ms keeps a 3.7x margin and still
// rejects every miscorrection of the top three nibbles (>= 256 ms).
constexpr int64_t kTimeTolMs = 500;
// Time granularity: every ms-of-minute word of the real captures is a whole
// second (iq50k: 23 of 23). Once a unit has sent kWholeSecondsLearned
// consecutive corroborated whole-second words, a word that is not one is a
// miscorrection: no single wrong nibble keeps a multiple of 1000 (k * 16^n
// has no factor 5). A unit with finer granularity never arms the rule.
constexpr uint16_t kWholeSecondsLearned = 3;
// Horizontal: the sonde reports its horizontal speed in the latitude word.
// Between two fixes it moves at most (reported speed + kSpeedMarginMps) per
// second plus kHorizontalMarginM of GPS noise / slot jitter; the reported
// speed counts at most up to kMaxHorizontalMps (jet-stream cores reach
// ~100 m/s), so a miscorrected speed field cannot open the gate further.
// Real iq50k capture: consecutive fixes 1-3 s apart moved <= 16 m.
constexpr double kMaxHorizontalMps = 150.0;
constexpr double kSpeedMarginMps = 25.0;
constexpr double kHorizontalMarginM = 30.0;
constexpr double kMetersPerDegLat = 111320.0;
// Vertical: the altitude word carries the climb rate of the same epoch, so
// the next altitude is predicted as alt + climb * dt; the residual allows
// kVerticalMarginM of GPS noise plus a vertical acceleration of
// kMaxVerticalAccel (burst: from ascent to free fall within seconds).
// Real iq50k capture: residual <= 3.4 m on every genuine pair (the one
// pair at 14 m holds the reference lane's known miscorrected 1130.90 m).
constexpr double kVerticalMarginM = 20.0;
constexpr double kMaxVerticalAccel = 15.0;
#endif


// Sync word 0x45CF, MSB first.
constexpr uint8_t kHeaderBits[16] = {0, 1, 0, 0, 0, 1, 0, 1,
                                     1, 1, 0, 0, 1, 1, 1, 1};

// Block geometry (bit offsets within the 280-bit frame).
struct BlockGeom {
    int start;     // first bit of the block
    int codewords; // Hamming(8,4) codewords in the block (= interleave width)
};
constexpr BlockGeom kConf{16, 7};
constexpr BlockGeom kDat1{72, 13};
constexpr BlockGeom kDat2{176, 13};

// Extended Hamming(8,4) decode of one codeword [d0 d1 d2 d3 p0 p1 p2 p3].
// Returns the corrected data nibble value (d0 = MSB) or -1 if the syndrome
// indicates >= 2 bit errors. When `corrections` is non-null it is incremented
// if a single-bit error was corrected.
int hammingDecode(const uint8_t code[8], uint8_t dataOut[4],
                  int* corrections = nullptr) {
    uint8_t d[4] = {uint8_t(code[0] & 1), uint8_t(code[1] & 1),
                    uint8_t(code[2] & 1), uint8_t(code[3] & 1)};
    const uint8_t p0 = code[4] & 1, p1 = code[5] & 1;
    const uint8_t p2 = code[6] & 1, p3 = code[7] & 1;

    // Syndrome bits: recomputed parity XOR received parity.
    const uint8_t s0 = uint8_t((d[1] ^ d[2] ^ d[3]) ^ p0);
    const uint8_t s1 = uint8_t((d[0] ^ d[2] ^ d[3]) ^ p1);
    const uint8_t s2 = uint8_t((d[0] ^ d[1] ^ d[3]) ^ p2);
    const uint8_t s3 = uint8_t((d[0] ^ d[1] ^ d[2]) ^ p3);
    const int weight = s0 + s1 + s2 + s3;

    // Single-flip signatures: a data-bit error flips the three parity checks
    // that cover it (weight 3); a parity-bit error flips only its own check
    // (weight 1, data unaffected); weight 0 is a clean codeword. Any other
    // syndrome weight means at least two errors.
    if (weight == 3) {
        if (!s0) d[0] ^= 1;
        else if (!s1) d[1] ^= 1;
        else if (!s2) d[2] ^= 1;
        else d[3] ^= 1;
        if (corrections != nullptr) ++*corrections;
    } else if (weight == 1) {
        if (corrections != nullptr) ++*corrections; // parity-bit error
    } else if (weight != 0) {
        return -1;
    }

    if (dataOut != nullptr) {
        for (int i = 0; i < 4; ++i) dataOut[i] = d[i];
    }
    return (d[0] << 3) | (d[1] << 2) | (d[2] << 1) | d[3];
}

// Deinterleave one block and Hamming-decode every codeword into nibble
// values. Returns false if any codeword is uncorrectable; `corrections`
// accumulates the number of corrected single-bit errors.
bool decodeBlock(const uint8_t* frameBits, const BlockGeom& g,
                 uint8_t* nibbles, int& corrections) {
    for (int c = 0; c < g.codewords; ++c) {
        uint8_t code[8];
        for (int b = 0; b < 8; ++b) {
            code[b] = frameBits[g.start + b * g.codewords + c] & 1;
        }
        const int v = hammingDecode(code, nullptr, &corrections);
        if (v < 0) return false;
        nibbles[c] = uint8_t(v);
    }
    return true;
}

bool headerMatches(const uint8_t* bits) {
    for (int i = 0; i < 16; ++i) {
        if ((bits[i] & 1) != kHeaderBits[i]) return false;
    }
    return true;
}

} // namespace

// (c) Piecewise-linear interpolation of kNtcRt8402 in (ln R, 1/T); end
// segments extrapolate. Exposed (declared in dfm_decoder.h) so tests can
// pin the lookup against the datasheet rows directly.
// Steinhart-Hart cubic, 1/T = p0 + p1 lnR + p2 lnR^2 + p3 lnR^3, obtained by
// ordinary least squares on the 25 datasheet rows above. Used ONLY below the
// table's coldest row (-55 C / 259960 Ohm), to extend the characteristic with
// curvature instead of a straight segment.
//
// Why: a radiosonde spends its coldest minutes below the datasheet, and
// extending the last segment's slope straight in (ln R, 1/T) UNDER-BENDS
// against a real NTC, so it reads warm. Measured against the operational
// reference with each flight compared to its OWN tropospheric level (so no
// per-sonde calibration can explain it), the straight extension was warm at the
// tropopause cold point in EVERY flight that reached -70 C: +0.08..+0.56 K,
// median +0.45, 9 of 9. With the cubic the median falls to +0.05 K.
//
// It reproduces the tabulated rows to 0.009 K -- the same curve; its value here
// is that a cubic keeps bending where a line does not. kNtcShJoin makes it meet
// the table exactly at -55 C, so there is no step and no kink at the join.
constexpr double kNtcSh[4] = {
    1.08772406e-03, 2.42305719e-04, 2.22075174e-06, 6.70422311e-08
};
constexpr double kNtcShJoin = 0.00190416;
constexpr double kNtcRColdest = 259960.0;   // the -55 C row

double dfmNtc8402TempC(double r_ohms) {
    if (r_ohms > kNtcRColdest) {
        const double l = std::log(r_ohms);
        const double inv =
            kNtcSh[0] + l * (kNtcSh[1] + l * (kNtcSh[2] + l * kNtcSh[3]));
        if (inv <= 0.0) return std::numeric_limits<double>::quiet_NaN();
        return 1.0 / inv - 273.15 + kNtcShJoin;
    }
    // r_ohms decreases as t_c increases; find the bracketing segment.
    int i = 0;
    while (i < kNtcRtCount - 2 && r_ohms < kNtcRt8402[i + 1].r_ohms) ++i;
    const double l0 = std::log(kNtcRt8402[i].r_ohms);
    const double l1 = std::log(kNtcRt8402[i + 1].r_ohms);
    const double y0 = 1.0 / (kNtcRt8402[i].t_c + 273.15);
    const double y1 = 1.0 / (kNtcRt8402[i + 1].t_c + 273.15);
    const double f = (std::log(r_ohms) - l0) / (l1 - l0);
    return 1.0 / (y0 + f * (y1 - y0)) - 273.15;
}

// ---------------------------------------------------------------------------
// Public interface
// ---------------------------------------------------------------------------

int DFMDecoder::hamming84(const uint8_t codeBits[8], uint8_t dataNibble[4]) {
    return hammingDecode(codeBits, dataNibble);
}

// Continuity acceptance for one position coordinate (see kPosJumpDeg): a
// value near the accumulated fix is accepted outright; a large jump is held
// as a pending candidate and accepted only when the channel's next update
// confirms it. Returns true when `v` may be applied to the accumulator.
bool DFMDecoder::positionStepOk(double v, bool seen, double current,
                                double& pending, bool& pendingHave) {
    if (!seen) return true; // no baseline yet
    if (std::abs(v - current) <= kPosJumpDeg) {
        pendingHave = false; // back on track: forget any candidate
        return true;
    }
    if (pendingHave && std::abs(v - pending) <= kPosConfirmDeg) {
        pendingHave = false; // relocation confirmed by a second frame
        return true;
    }
    pending = v; // hold: first sight of a jump (or a drifting candidate)
    pendingHave = true;
    return false;
}

bool DFMDecoder::gatesActive() const {
#if SONDE_DECODER_TRUST_GATES
    return slot_clock_;
#else
    return false;
#endif
}

// Is `v` consistent with the reference `ref` (sonde-reported rate `refRate`)
// applied in slot `refSlot`, given the slots elapsed since? IEEE basic
// operations only (no libm), so the decision is identical on every platform.
bool DFMDecoder::gateConsistent(const GatedChannel& g, double v, double ref,
                                double refRate, int64_t refSlot,
                                GateKind kind) const {
#if SONDE_DECODER_TRUST_GATES
    const int64_t dslots = frame_slot_ - refSlot;
    if (dslots < 0 || dslots > kGateStaleSlots) return false;
    const double dt = double(dslots) * kSlotSeconds;
    switch (kind) {
    case GateKind::TimeMs: {
        if (g.whole >= kWholeSecondsLearned && int64_t(v) % 1000 != 0) return false;
        // ms-of-minute predicted from the slot clock, compared circularly.
        const int64_t expected = (int64_t(ref) + dslots * kSlotMs) % 60000;
        int64_t d = std::llabs(int64_t(v) - expected);
        if (d > 30000) d = 60000 - d;
        return d <= kTimeTolMs;
    }
    case GateKind::Lat:
    case GateKind::Lon: {
        double speed = refRate < 0.0 ? 0.0 : refRate;
        if (speed > kMaxHorizontalMps) speed = kMaxHorizontalMps;
        double boundDeg = ((speed + kSpeedMarginMps) * dt + kHorizontalMarginM) /
                          kMetersPerDegLat;
        double d = std::abs(v - ref);
        if (kind == GateKind::Lon) {
            // Metres per degree of longitude shrink with cos(lat); 1 - x^2/2
            // is a lower bound of cos x, so the bound stays conservative.
            const double x = (g_lat_.have ? g_lat_.ref : accum_.latitude_deg) *
                             (3.14159265358979323846 / 180.0);
            double c = 1.0 - 0.5 * x * x;
            if (c < 0.05) c = 0.05;
            boundDeg /= c;
            if (d > 180.0) d = 360.0 - d; // antimeridian
        }
        return d <= boundDeg;
    }
    case GateKind::Alt:
        return std::abs(v - (ref + refRate * dt)) <=
               kVerticalMarginM + 0.5 * kMaxVerticalAccel * dt * dt;
    }
    return false;
#else
    (void)g;
    (void)v;
    (void)ref;
    (void)refRate;
    (void)refSlot;
    (void)kind;
    return true;
#endif
}

// One value on a gated channel (dfm_decoder.h GatedChannel). Returns true
// when it may be applied.
bool DFMDecoder::gateStep(GatedChannel& g, double v, double rate, GateKind kind) {
#if SONDE_DECODER_TRUST_GATES
    const int64_t s = frame_slot_;
    auto adopt = [&](bool confirmed) {
        if (kind == GateKind::TimeMs) {
            const bool whole = int64_t(v) % 1000 == 0;
            if (!whole) g.whole = 0;
            else if (!confirmed) g.whole = 1;
            else if (g.whole < UINT16_MAX) ++g.whole;
        }
        g.have = true;
        g.confirmed = confirmed;
        g.ref = v;
        g.ref_rate = rate;
        g.ref_slot = s;
        g.cand = false;
        return true;
    };
    if (!g.have || s < g.ref_slot || s - g.ref_slot > kGateStaleSlots) {
        return adopt(false); // (re)start: applied, not yet corroborated
    }
    if (gateConsistent(g, v, g.ref, g.ref_rate, g.ref_slot, kind)) return adopt(true);
    if (!g.confirmed) return adopt(false); // two uncorroborated: newest wins
    if (g.cand && gateConsistent(g, v, g.cand_value, g.cand_rate, g.cand_slot, kind)) {
        return adopt(true); // the held jump repeated: genuine
    }
    g.cand = true; // hold: a miscorrection never repeats
    g.cand_value = v;
    g.cand_rate = rate;
    g.cand_slot = s;
    return false;
#else
    (void)g;
    (void)v;
    (void)rate;
    (void)kind;
    return true;
#endif
}

// Apply one decoded DAT block (12 data nibbles + 1 channel-type nibble) to
// the cross-frame accumulator. The 48 data bits form a big-endian word
// (nibble 0 is most significant).
void DFMDecoder::applyDat(const uint8_t nib[13]) {
    uint64_t w = 0;
    for (int i = 0; i < 12; ++i) w = (w << 4) | (nib[i] & 0xF);
    const uint32_t hi32 = uint32_t(w >> 16);    // data bits 0..31
    const uint16_t lo16 = uint16_t(w & 0xFFFF); // data bits 32..47

    switch (nib[12]) {
        case 0: // status channel: packet counter in the low byte
            accum_.frame_counter = uint32_t(w & 0xFF);
            break;
        case 1: // UTC time channel: ms WITHIN the current minute in lo16
            // Combined with the date channel's minute (case 8) this yields a
            // full Unix timestamp. Without a date there is nothing to anchor
            // the milliseconds to, so the timestamp stays 0 (= unknown): a
            // partial value like "38000 ms past the epoch" would read as
            // 1970-01-01T00:00:38Z downstream, which the uploader would send
            // and SondeHub would reject — 0 lets the uploader substitute the
            // receive time instead. The minute rollover between date-channel
            // visits (every ~5-10 s) is carried locally: a DECREASE of the
            // ms-of-minute between consecutive time frames means the minute
            // ticked over. Gated on a CONFIRMED date (`!pend_date_have_`):
            // while the date gate is holding a jump candidate, the running
            // base is known to disagree with the sonde by more than the step
            // bound — advancing and emitting it publishes a wrong absolute
            // time (seen in the field: after a reception gap of several
            // minutes the post-gap date was held while this channel kept
            // drifting the PRE-GAP base, so frames went out with a time
            // about as stale as the gap was long, beside a correct
            // position). During the hold the timestamp stays 0 (= unknown,
            // set at hold time below) and the uploader substitutes the
            // receive time, which is correct on a live decode.
#if SONDE_DECODER_TRUST_GATES
            // Trust gate: the ms-of-minute must follow the frame-slot clock
            // (gateConsistent). A held word leaves the time unknown (0) for
            // this cycle, like a held date word, so no position is tagged
            // with a time that is about to be contradicted.
            if (lo16 <= kMaxMsOfMinute && gatesActive() &&
                !gateStep(g_time_, double(lo16), 0.0, GateKind::TimeMs)) {
                accum_.timestamp_utc_ms = 0;
                break;
            }
#endif
            if (lo16 <= kMaxMsOfMinute && have_date_ && !pend_date_have_) {
                // Rollover carry, with wrap-sized hysteresis (see
                // kMinuteWrapHysteresisMs): only a true 59xxx -> 0xxx wrap
                // advances the base; a small corrupt DECREASE must not fake
                // a +60 s step.
                if (last_min_ms_ >= 0 &&
                    int32_t(lo16) + kMinuteWrapHysteresisMs < last_min_ms_) {
#if SONDE_DECODER_TRUST_GATES
                    // Trust gate: a wrap is real only if the frame-slot clock
                    // says the minute ran out since the last applied word; a
                    // large decrease without that is a corrupt word, and a
                    // false carry would shift every timestamp by +60 s until
                    // the true minute caught up (the date channel refuses to
                    // rewind the base). Held: the time stays unknown.
                    if (gatesActive() && time_slot_ != INT64_MIN &&
                        frame_slot_ >= time_slot_ &&
                        frame_slot_ - time_slot_ <= kGateStaleSlots &&
                        last_min_ms_ + (frame_slot_ - time_slot_) * kSlotMs +
                                kTimeTolMs < 60000) {
                        accum_.timestamp_utc_ms = 0;
                        break;
                    }
#endif
                    minute_base_ms_ += 60000; // minute rolled over
                }
                last_min_ms_ = int32_t(lo16);
                accum_.timestamp_utc_ms = minute_base_ms_ + lo16;
                time_slot_ = frame_slot_;
            }
            break;
        case 2: // latitude (deg * 1e7) + horizontal speed (cm/s)
            if (gatesActive()
                    ? gateStep(g_lat_, double(int32_t(hi32)) * 1e-7,
                               double(lo16) * 0.01, GateKind::Lat)
                    : positionStepOk(double(int32_t(hi32)) * 1e-7, seen_lat_,
                                     accum_.latitude_deg, pend_lat_,
                                     pend_lat_have_)) {
                accum_.latitude_deg = double(int32_t(hi32)) * 1e-7;
                accum_.speed_mps = double(lo16) * 0.01;
                seen_lat_ = true;
                lat_epoch_ms_ = accum_.timestamp_utc_ms;
                lat_slot_ = frame_slot_;
            }
            break;
        case 3: // longitude (deg * 1e7) + course over ground (deg * 1e2)
            if (gatesActive()
                    ? gateStep(g_lon_, double(int32_t(hi32)) * 1e-7,
                               accum_.speed_mps, GateKind::Lon)
                    : positionStepOk(double(int32_t(hi32)) * 1e-7, seen_lon_,
                                     accum_.longitude_deg, pend_lon_,
                                     pend_lon_have_)) {
                accum_.longitude_deg = double(int32_t(hi32)) * 1e-7;
                accum_.heading_deg = double(lo16) * 0.01;
                seen_lon_ = true;
                lon_epoch_ms_ = accum_.timestamp_utc_ms;
                lon_slot_ = frame_slot_;
            }
            break;
        case 4: { // altitude (m * 1e2) + climb rate (signed, m/s * 1e2)
            // Plausibility gate (see kMinAltitudeMeters above): lat/lon are
            // already defended by positionStepOk, and this channel needs the
            // same protection — a date-channel block whose channel nibble
            // miscorrects to 4 decodes as a ~21,000 km altitude. Both fields
            // come from the SAME 48-bit word, so one impossible field means
            // the whole word is untrustworthy: on rejection NEITHER is
            // applied and the accumulator keeps the last good altitude/climb
            // — the frame still emits its (independently gated) lat/lon with
            // a momentarily stale altitude, which beats both a 21,000 km
            // spike and dropping the fix entirely. The scale (0.01) and the
            // int32 cast are correct for genuine frames; only the gate is
            // new.
            const double alt = double(int32_t(hi32)) * 0.01;
            const double climb = double(int16_t(lo16)) * 0.01;
            if (alt >= kMinAltitudeMeters && alt <= kMaxAltitudeMeters &&
                climb >= -kMaxDescentMps && climb <= kMaxAscentMps &&
                (!gatesActive() || gateStep(g_alt_, alt, climb, GateKind::Alt))) {
                accum_.altitude_meters = alt;
                accum_.climb_rate_mps = climb;
                alt_epoch_ms_ = accum_.timestamp_utc_ms;
                alt_slot_ = frame_slot_;
            }
            break;
        }
        case 8: { // UTC date channel: packed calendar date, minute precision
            // hi32 = year[31:20] month[19:16] day[15:11] hour[10:6]
            // minute[5:0] (layout verified against two real captures with
            // known absolute times — see the header comment). Establishes
            // the epoch-milliseconds base of the current UTC minute; the
            // time channel (case 1) adds the milliseconds within it. Range
            // gates keep a miscorrected date from anchoring the clock to
            // nonsense; the uploader additionally refuses any sonde time far
            // from the receive time.
            const int year = int(hi32 >> 20);
            const int month = int((hi32 >> 16) & 0xF);
            const int day = int((hi32 >> 11) & 0x1F);
            const int hour = int((hi32 >> 6) & 0x1F);
            const int minute = int(hi32 & 0x3F);
            if (year >= 2000 && year <= 2099 && month >= 1 && month <= 12 &&
                day >= 1 && day <= 31 && hour <= 23 && minute <= 59) {
                const int64_t base =
                    (daysFromCivil(year, month, day) * 86400 +
                     int64_t(hour) * 3600 + int64_t(minute) * 60) * 1000;
                // Continuity gate (see kDateStepMaxMs): the range gates
                // above cannot catch a miscorrected word whose every field
                // is individually plausible but whose HOUR is wrong — field-
                // observed at ~0.04% of a whole flight, off by hours. Same
                // candidate-confirm shape as positionStepOk: accept the
                // bootstrap date, or a base within the step bound of the
                // running clock, or a base confirming a held candidate
                // (genuine reacquisition — the date channel repeats seconds
                // later); otherwise hold it. A one-off miscorrection never
                // repeats and is dropped.
#if SONDE_DECODER_TRUST_GATES
                // Trust gate: while the clock runs on corroborated time words
                // the current minute is KNOWN (minute base + last applied ms
                // + slots since), so a date word must name exactly it -- or
                // the previous minute just after a wrap (the stale repeat
                // handled below), or the next one within 2 s of the wrap. A
                // miscorrected minute nibble (+/-1..15 min, inside the 5 min
                // continuity bound) shifted every timestamp until the true
                // minute caught up (measured: +118 s on epoch-complete
                // records). It is held like any jump; a second identical
                // word takes the existing confirmation path.
                // A date word naming exactly the minute of the running clock
                // corroborates the base (+1); the tolerated wrap neighbours
                // leave it as it was (0); anything else un-corroborates it
                // (-1). Only a corroborated base may stamp an archive epoch
                // (date_confirmed_, processFrame), so a miscorrected FIRST
                // date word cannot either.
                int dateVerdict = -1;
                if (gatesActive() && have_date_ && pend_date_have_) {
                    if (base == pend_date_base_ && !date_confirmed_) {
                        // Two date words agree against a base no second word
                        // ever corroborated (a miscorrected FIRST date word):
                        // the base is the error. Rebase -- the never-rewind
                        // rule below protects a corroborated base only;
                        // measured: a +1 min bootstrap word otherwise held
                        // every later date and then carried a +60 s shift
                        // onto epoch-complete records. The time channel
                        // restamps on its next word.
                        minute_base_ms_ = base;
                        last_min_ms_ = -1;
                        pend_date_have_ = false;
                        date_confirmed_ = true;
                        accum_.timestamp_utc_ms = 0;
                        break;
                    }
                    dateVerdict = base == minute_base_ms_ ? 1 : -1;
                } else if (gatesActive() && have_date_) {
                    if (last_min_ms_ >= 0 && g_time_.confirmed &&
                        time_slot_ != INT64_MIN && frame_slot_ >= time_slot_ &&
                        frame_slot_ - time_slot_ <= kGateStaleSlots) {
                        const int64_t now = minute_base_ms_ + last_min_ms_ +
                                            (frame_slot_ - time_slot_) * kSlotMs;
                        const int64_t phase = now % 60000;
                        const int64_t expect = now - phase;
                        const bool exact = base == expect;
                        const bool ok = exact ||
                                        (base == expect - 60000 && phase < 15000) ||
                                        (base == expect + 60000 && phase >= 58000);
                        if (!ok) {
                            pend_date_base_ = base;
                            pend_date_have_ = true;
                            accum_.timestamp_utc_ms = 0;
                            break;
                        }
                        dateVerdict = exact ? 1 : 0;
                    } else {
                        dateVerdict = base == minute_base_ms_ ? 1 : -1;
                    }
                }
#endif
                bool accept;
                if (!have_date_) {
                    accept = true; // bootstrap: nothing to be continuous with
                } else if (std::llabs(base - minute_base_ms_) <=
                           kDateStepMaxMs) {
                    pend_date_have_ = false; // normal progression
                    accept = true;
                } else if (pend_date_have_ &&
                           std::llabs(base - pend_date_base_) <=
                               kDateStepMaxMs) {
                    // Relocation CONFIRMED: two date words agreed within
                    // kDateStepMaxMs, so the relocated clock is genuine.
                    // Whether it also indicts the accumulated IDENTITY
                    // depends on the relocation's MAGNITUDE relative to the
                    // running clock, |base - minute_base_ms_| — still the
                    // pre-jump base here, because the hold arm below only
                    // blanks the emitted timestamp and never touches
                    // minute_base_ms_. Two bands, split by kEmitterGapMaxMs
                    // (deliberately NOT kDateStepMaxMs — see both constants):
                    //
                    // WITHIN kEmitterGapMaxMs (a 5-10 min gap): a long but
                    // tolerated fade. The chosen operational margin is
                    // 10 minutes of silence before a sonde must re-identify;
                    // adopt the new base via the accept path below and keep
                    // the serial, its confirmation, and the whole
                    // accumulator. The date gate's own 5-minute continuity
                    // bound stays in force for its separate job — rejecting
                    // hour-scale miscorrected date words — which is why the
                    // word still had to pass the hold-and-corroborate cycle
                    // to get here.
                    //
                    // BEYOND kEmitterGapMaxMs: positive evidence of a NEW
                    // EMITTER, treated exactly like a disagreeing serial
                    // assembly (handleConf). A DFM sonde's clock is real GPS
                    // UTC and advances continuously, so >10 min of
                    // unaccounted time means a new emitter on this frequency
                    // (frequency-reuse relaunch — no retune fires, so
                    // reset() cannot save us: a sonde rising from the pad
                    // hours after another left the air on the same frequency
                    // has its frames carried under the first one's CONFIRMED
                    // serial until a full disagreeing serial assembly lands,
                    // which can take a minute and more)
                    // — or a reacquisition after a deep fade, which
                    // DOES happen: a genuine within-flight fade of about
                    // half an hour has been recorded (see
                    // kEmitterGapMaxMs). Firing on those is accepted, because
                    // the cost of a false invalidation is bounded and cheap: a
                    // same-sonde reacquisition re-confirms its serial over
                    // the next assembly cycle (~10-40 s), during which
                    // records carry a blank serial and are correctly skipped
                    // by the uploader. The cost of a miss is permanent
                    // pollution of a public database.
                    pend_date_have_ = false;
                    if (std::llabs(base - minute_base_ms_) >
                        kEmitterGapMaxMs) {
                        // Nothing accumulated under the old clock may survive
                        // — not the serial (least of all its CONFIRMED flag),
                        // not the position/PTU, not the CONF channel
                        // bookkeeping. Wipe everything, then re-seed only the
                        // facts carried by THIS frame: the frame-grid slot
                        // the caller stamped before decode (the wipe zeroes
                        // it, and the epoch-span tags any later applyDat of
                        // this same frame sets must sit on the true grid, not
                        // at slot 0), the family the frame format proved
                        // (processFrame's Unknown->DFM default ran before
                        // this handler), and — via the accept path below,
                        // which sees a post-wipe have_date_ == false and
                        // takes the BOOTSTRAP arm — the newly confirmed date
                        // itself, plus its sats byte. Any serial half
                        // handleConf collected earlier in this same frame is
                        // discarded with the rest (half_mask_ = 0), so an old
                        // high half can never combine with a new low half
                        // into a chimera serial after this point. The
                        // position refills from the next DAT channels (a
                        // fresh accumulator has no continuity baseline to
                        // hold them back), and position_epoch_complete stays
                        // false until a whole fix assembles under the new
                        // clock.
                        const int64_t slot = frame_slot_;
                        invalidateForNewEmitter();
                        frame_slot_ = slot;
                        accum_.type = Type::DFM; // family proven by THIS frame
                    }
                    accept = true; // bootstrap (post-wipe) or plain adoption
                } else {
                    pend_date_base_ = base; // first sight of a jump: hold
                    pend_date_have_ = true;
                    accept = false;
                    // The running clock is now UNCONFIRMED: either this word
                    // is a one-off miscorrection (the hold clears on the
                    // next date frame, ~seconds) or the base is stale after
                    // a gap (the jump confirms and replaces it). In both
                    // cases the honest value until resolution is "unknown":
                    // 0 makes the consumer fall back to the receive time
                    // instead of an up-to-minutes-stale decoded time.
                    accum_.timestamp_utc_ms = 0;
                }
                if (accept) {
                    const bool bootstrap = !have_date_;
                    have_date_ = true;
                    // An accepted date word must never REWIND the running
                    // base. The date channel names a minute the sonde may
                    // re-broadcast for several seconds AFTER the ms channel
                    // has already carried the wrap into the next minute
                    // (field-observed as a once-per-minute -60 s timestamp
                    // spike: a post-wrap repeat of the pre-wrap minute
                    // rewound the base and stamped ~5-10 s of fresh
                    // positions a full minute stale). Only a fresh or
                    // genuinely ADVANCED minute may (re)anchor the clock.
                    if (bootstrap || base > minute_base_ms_) {
                        minute_base_ms_ = base;
                        // A fresh date names the CURRENT minute: restart the
                        // rollover tracking so a pre-date ms value can't fake
                        // a wrap.
                        last_min_ms_ = -1;
                    } else if (base == minute_base_ms_) {
                        // Same-minute refresh: the running clock already
                        // agrees. Keep last_min_ms_ ARMED — resetting it here
                        // would blind the ms channel's rollover carry to a
                        // wrap that follows the refresh (a -59 s step).
                    } else if (minute_base_ms_ - base == 60000 &&
                               last_min_ms_ >= 0 && last_min_ms_ < 15000) {
                        // Stale post-wrap repeat: the ms channel just carried
                        // the wrap (ms-of-minute still small) and this word
                        // re-names the minute BEFORE it. The word is genuine
                        // but late — keep the advanced base; do NOT rewind.
                    } else {
                        // Backward at any other phase: the running base
                        // itself may be wrong (an earlier miscorrected
                        // forward word the step gate let through). Route the
                        // word through the pend/confirm hold instead of
                        // instant acceptance, and emit "unknown" until it
                        // resolves — mirroring the held-jump arm above,
                        // including withholding the sats credit.
                        pend_date_base_ = base;
                        pend_date_have_ = true;
                        accum_.timestamp_utc_ms = 0;
                        break;
                    }
                    // The date channel's high lo16 byte is the GNSS
                    // satellite count. Established EMPIRICALLY against
                    // SondeHub on two independent flights (raw channel value
                    // vs. the archive's independently decoded `sats` at the
                    // same absolute time):
                    //   - the flight of testdata/dfm_real_serial_iq50k_i16.bin:
                    //     every ch-8 word of a half-minute window carried
                    //     lo16 = 0x1300 -> 0x13 = 19; SondeHub sats = 19
                    //     across that window.
                    //   - the flight of testdata/dfm_real_iq250k_i16.bin:
                    //     lo16 = 0x1400 -> 0x14 = 20; SondeHub sats = 20.
                    // The low lo16 byte was 0x00 in every observed frame
                    // (meaning unknown; not decoded). Decoded only from an
                    // ACCEPTED date word (range gates AND the continuity
                    // gate): a word whose channel nibble miscorrected to 8
                    // must not forge a satellite count any more than a
                    // timestamp. The range gate rejects absurd counts; 0
                    // stays "unknown" (-1) because no genuine 0-sat frame
                    // has ever been observed to calibrate it.
#if SONDE_DECODER_TRUST_GATES
                    if (bootstrap || dateVerdict < 0) {
                        date_confirmed_ = false;
                    } else if (dateVerdict > 0) {
                        date_confirmed_ = true;
                    }
#endif
                    const int sats = int(lo16 >> 8);
                    if (sats >= 1 && sats <= 48) accum_.sats = sats;
                }
            }
            break;
        }
        default:
            // Other channels (PTU) are follow-on increments.
            break;
    }
}

// One CONF block: nibble 0 = channel id, nibbles 1..6 = 24-bit payload. The
// sonde rotates the channel id across frames; high channels broadcast the
// unit serial. The serial is accepted on the FIRST complete assembly (the
// Hamming(8,4) FEC already validated every nibble) and marked CONFIRMED once
// a second assembly matches it.
//
// -------------------- CONF-structure detector ------------------------------
//
// The serial/generation recognition below is
// a detector over the CONF rotation's MEASURED structure, derived entirely
// from this repo's own three off-air captures by instrumenting this decoder
// and logging every accepted CONF block (channel id + 24-bit payload).
//
// SURVEY RESULTS (the derivation record — auditable against the fixtures):
//
//   dfm_real_serial_iq50k (a DFM17 by SondeHub's record of the flight, 30 s,
//   131 frame slots, ~104 CONF blocks decoded):
//     - The CONF channel rotates in a fixed 4-frame subcycle [0, 1, 2, X]
//       with the high slot X stepping 3,4,5,6,7,8,9,A across subcycles:
//       X by frame slot = 9@1, A@5, 3@9, 4@13, 5@17, 6@21, 7@25, 8@29,
//       (lost@33), A@37, 3@41, ... 9@65, A@69, ... 9@97, A@101, ... 9@129.
//       Full rotation = 8 subcycles = 32 slots (~7.2 s) — matching the
//       already-documented 7-10 s reference/battery/serial cadence.
//     - Channel 9's payload was 000000 on EVERY visit (slots 1, 65, 97,
//       129): the rotation's IDLE slot, leading nibble 0.
//     - Channel 0xA carried, on every visit, a 0xC leading nibble, a 16-bit
//       half, and a half-index low nibble 0/1 (C017E0 / C28FC1 alternating
//       = halves 0x017E / 0x28FC, which join to the serial SondeHub has for
//       that flight). NO other channel ever carried the 0xC-marked
//       half shape (ch 6 = 07C3A0, ch 7 = 001B70/001BE0/001CC0, ch 8 =
//       07E900/07E9A0 — all leading nibble 0).
//     - The serial slot 0xA is simultaneously (a) the slot the rotation
//       visits immediately after the idle slot 9 and (b) the highest slot
//       of the rotation. Both formulations agree on every capture on file.
//   dfm_real_iq250k (a DFM17 by SondeHub's record of the flight, 2.75 s):
//     same rotation tail observed: X = 8@1, 9@5 (payload 000000), A@9
//     (a 0xC-marked block with half-index 1: the low half of that sonde's
//     serial; the high half does not come round within the recording).
//     Consistent with every fact above.
//   dfm_real_fm96k (0.56 s, 2 frames): X slot not visited; consistent.
//
// DETECTOR: two independent observables identify the serial slot.
//   (1) IDLE ADJACENCY — an idle word (payload low 20 bits zero, channel
//       above the analog block) names the idle slot; the serial rides the
//       rotation's next slot (idle+1). Measured: 9 -> 0xA everywhere.
//       The idle word's leading nibble is the generation tag: 0 on every
//       measured 32-bit-serial unit; nonzero selects the legacy 24-bit
//       serial format (see the legacy note below). The tag is an observable
//       like any other: on an established detector a CHANGED marker is held
//       and requires a corroborating repeat before the serial
//       interpretation may flip — one FEC-miscorrected nibble in an
//       otherwise-genuine idle word must never re-read the next serial word
//       under the wrong format and wipe a confirmed identity.
//   (2) SERIAL-WORD STRUCTURE — a high slot repeatedly carrying the
//       measured half shape (leading 0xC, half-index nibble 0/1) is the
//       serial slot, established after either a corroborating repeat or
//       agreement with (1).
// Each observable, once established, is moved only by CORROBORATED
// disagreement (a repeat of the conflicting sighting): a single
// FEC-miscorrected channel id — a measured reality on these captures — is
// absorbed without knocking the detector off an established slot.
// Confidence (idle sightings, assemblies agreeing, rotation-period
// consistency) is counted and surfaced via configStatus(): the generation
// call is corroborated evidence, never a one-frame guess.
// ---------------------------------------------------------------------------
void DFMDecoder::handleConf(const uint8_t nib[7]) {
    const uint8_t ch = uint8_t(nib[0] & 0xF);
    uint32_t payload = 0; // nibble 1 most significant
    for (int i = 1; i < 7; ++i) payload = (payload << 4) | (nib[i] & 0xF);

    // ---- Detector observable (1): the idle slot -----------------------------
    // An idle word is a channel above the analog block (0..4, our own RE —
    // see the analog section below) whose five trailing payload nibbles are
    // zero. Measured: ch 9 payload 000000 on every visit in all three
    // captures; the DFM-06 family's idle word carries a nonzero leading
    // nibble (only the (idle 5, marker 8) point is exercised by this repo's
    // fixtures — see the legacy note below). First sighting on a fresh
    // detector adopts immediately (the rotation re-visits the idle slot
    // every ~7 s, so a wrong bootstrap self-heals via the corroborated-
    // conflict path); afterwards a CONFLICTING channel must repeat before
    // it may re-point the detector — a one-off miscorrected id is absorbed.
    //
    // The MARKER nibble gets the same corroboration discipline as the
    // channel id, and for a harder reason: it is the sole selector of the
    // legacy serial interpretation (see the legacy note below), so a single
    // FEC-miscorrected marker on the CORRECT idle channel would flip a
    // tracked DFM17 into legacy mode instantly — the next genuine 0xC-marked
    // half word then misread as a disagreeing 24-bit serial and wiped the
    // CONFIRMED identity (field-shaped failure: idle word 0x800000 on slot
    // 9, one corrupted nibble of the real all-zero idle word). Therefore, on
    // an ESTABLISHED detector a marker that differs from the corroborated
    // one is held as a candidate and takes effect only when a later idle
    // sighting repeats it; a sighting of the established marker drops the
    // candidate (a miscorrection never repeats). Only a BOOTSTRAP (fresh
    // detector) adopts the marker on first sight, like the slot itself:
    // there is no accumulated identity a wrong bootstrap could destroy, and
    // it self-heals through this same corroboration path.
    if (ch > 4 && (payload & 0xFFFFF) == 0) {
        const uint8_t m = uint8_t(nib[1] & 0xF);
        if (idle_ch_ == 0 || ch == idle_ch_) {
            if (idle_ch_ == 0) {
                idle_marker_ = m; // bootstrap: nothing at risk yet
                marker_cand_held_ = false;
            } else if (m == idle_marker_) {
                marker_cand_held_ = false; // agreement: drop any candidate
            } else if (marker_cand_held_ && m == marker_cand_) {
                idle_marker_ = m; // corroborated interpretation change
                marker_cand_held_ = false;
            } else {
                marker_cand_ = m; // hold: one sighting is never enough to
                marker_cand_held_ = true; // change the serial interpretation
            }
            idle_ch_ = ch;
            idle_cand_ch_ = 0;
            if (idle_visits_ < UINT16_MAX) ++idle_visits_;
            // Rotation-period measurement (confidence observable): the
            // interval between idle visits on the frame-slot clock.
            // Measured on the 30 s capture: 32 slots, twice corroborated
            // (one interval read 64 because the idle visit at slot 33 was
            // lost to noise — an inflated interval only resets the
            // confirmation count, it can never forge a shorter period).
            if (idle_seen_slot_ != INT64_MIN &&
                frame_slot_ > idle_seen_slot_) {
                const int64_t iv = frame_slot_ - idle_seen_slot_;
                if (iv == cycle_slots_) {
                    if (cycle_confirms_ < UINT16_MAX) ++cycle_confirms_;
                } else {
                    cycle_slots_ = iv;
                    cycle_confirms_ = 1;
                }
            }
            idle_seen_slot_ = frame_slot_;
        } else if (ch == idle_cand_ch_) {
            // Corroborated conflict: the idle slot genuinely moved (a
            // different rotation layout is on air). Re-point and restart
            // the corroboration counters — nothing here touches the
            // accepted serial; only a disagreeing serial assembly (or a
            // confirmed clock relocation, see applyDat) invalidates
            // identity. The marker is adopted only when BOTH conflicting
            // sightings carried it (that pair IS its corroborating repeat);
            // a disagreeing pair proves the slot but not the marker, which
            // then fails safe to 0 — the interpretation under which a
            // misjudged legacy word merely fails to parse as a half word,
            // never forges a serial — with the latest sighting held as the
            // candidate for the normal corroboration path above.
            idle_ch_ = ch;
            if (m == idle_cand_marker_) {
                idle_marker_ = m; // seen on both conflicting sightings
                marker_cand_held_ = false;
            } else {
                idle_marker_ = 0; // slot corroborated, marker not
                marker_cand_ = m;
                marker_cand_held_ = true;
            }
            idle_cand_ch_ = 0;
            idle_visits_ = 1;
            idle_seen_slot_ = frame_slot_;
            cycle_slots_ = 0;
            cycle_confirms_ = 0;
        } else {
            idle_cand_ch_ = ch; // single conflicting sighting: hold, absorb
            idle_cand_marker_ = m;
        }
    }

    // Battery voltage, CONF channel 5 — decoded ONLY for the configuration
    // generation we have corroborated (serial channel 0xA, the layout both
    // ground-truth units below transmit): payload bits [19:4] are the
    // battery voltage in MILLIVOLTS, low nibble 0. Established EMPIRICALLY
    // (raw channel value vs. SondeHub's independently decoded `batt` at the
    // same absolute time), on the flight of dfm_real_serial_iq50k:
    //   payload 0x015030 -> 0x1503 = 5379 mV (SondeHub 5.38 V)
    //   payload 0x015010 -> 0x1501 = 5377 mV (SondeHub 5.37 V)
    //   payload 0x014FD0 -> 0x14FD = 5373 mV (SondeHub 5.37 V)
    // and the value tracked the archive's slow discharge across the whole
    // window. On a unit whose config generation is unknown (serial channel
    // not 0xA) channel 5's meaning is unverified and the battery stays NaN:
    // an absent field is honest, a plausible-but-unvalidated one is
    // fabrication.
    // The corroborated-generation gate: TRUE only when the detector has
    // identified serial slot 0xA — via idle adjacency (measured: idle 9 ->
    // serial 0xA on both ground-truth units) or via the established
    // serial-word structure. Any other (or no) identification leaves every
    // generation-gated field absent.
    const bool knownDfm17Layout =
        (idle_ch_ != 0 && uint8_t(idle_ch_ + 1) == 0xA) || struct_ch_ == 0xA;
    if (ch == 5 && knownDfm17Layout && (payload & 0xF) == 0) {
        const uint32_t mv = payload >> 4;
        if (mv >= 100 && mv <= 20000) accum_.battery_v = float(mv) * 1e-3f;
    }

    // Nominal air temperature from the CONF analog measurement channels.
    //
    // Channel layout, established by our own RE against the SondeHub archive
    // (constants and provenance at kThermScaleOhms above):
    //   ch 0 = NTC thermistor count      (varies with air temperature)
    //   ch 3 = offset-reference count    (~constant per unit)
    //   ch 4 = scale-reference count     (~constant per unit)
    // Payload encoding: 1 exponent nibble + 5 mantissa nibbles, value =
    // mantissa / 2^exponent. Verified three independent ways on real
    // captures: channel 1 re-emitted the same physical value under
    // exponents 0xA and 0xB (382 vs 380 counts); the battery channel's
    // value equals exactly 16x its separately verified millivolt field; and
    // the temperature produced below reproduces the SondeHub archive.
    //
    // Channel identification: on the flight of dfm_real_serial_iq50k the archive
    // temperature is non-monotonic (a plateau and rebound mid-capture)
    // and only channel 0 mirrors it — detrended correlation of count vs
    // archive temp is -0.91 for ch 0 (count up = resistance up = NTC
    // colder) against -0.52 for ch 2, which rises strictly monotonically
    // through the wiggle and therefore is NOT the air thermistor.
    //
    // Ratiometric recovery (c): the count-to-ohms gain is unknown and
    // drifts, but it multiplies every channel alike, so
    //   R = (f_therm - f_offset) / f_scale * kThermScaleOhms
    // cancels it; then the datasheet R/T table inverts the NTC curve
    // (after the shunt-equivalent correction — constants and provenance
    // at kThermScaleOhms above). Cross-flight accuracy vs the SondeHub
    // archive, measured on two independent full flights (+27..-64 C,
    // ~75k matched frames): per-10-K-band bias within ~0.3 K across the
    // cold profile / free troposphere, growing to -0.5..-0.7 K in the
    // warmest surface bands (20-40 C); per-frame scatter 0.2-0.6 K — an
    // honest figure of ~+/-1 K for any single frame. No radiation or
    // time-constant correction is applied, and per-unit factory
    // calibration is never transmitted, so this is a NOMINAL-calibration
    // temperature.
    //
    // Gated on the corroborated serial-channel-0xA generation exactly like
    // the battery: on an unknown generation the channel assignment is
    // unverified and the temperature stays NaN — absent is honest,
    // plausible-but-unvalidated is fabrication. The physical envelope
    // rejects any ratio containing a residual FEC-miscorrected count, so a
    // foreign word can never forge a temperature.
    if (ch <= 4) {
        const double v =
            double(payload & 0xFFFFF) / double(1u << (payload >> 20));
        // Raw channel exposure (offline analysis): exactly the count THIS
        // frame's CONF block measured — one analog channel per frame — under
        // the shared cross-protocol keys. Channels 1/2 are not the air
        // thermistor (see the identification note above) and are not named.
        if (ch == 0) {
            f_therm_ = v;
            have_therm_ = true;
            therm_slot_ = frame_slot_;
            accum_.addRawChannel("therm", v);
        } else if (ch == 3) {
            f_ref_off_ = v;
            have_ref_off_ = true;
            ref_off_slot_ = frame_slot_;
            accum_.addRawChannel("ref_offset", v);
        } else if (ch == 4) {
            f_ref_scale_ = v;
            have_ref_scale_ = true;
            ref_scale_slot_ = frame_slot_;
            accum_.addRawChannel("ref_scale", v);
        }
        // Staleness bound (see the slot members in the header for why the two
        // kinds of input get very different budgets). Without this the latches
        // never expire: once all three had been seen ONCE, a temperature was
        // recomputed and emitted on every later CONF frame from whatever was
        // held, so a thermistor channel that stopped decoding would keep
        // reporting its last count as a current measurement — invisible in the
        // value itself, which is what makes it dangerous.
        const bool trio_fresh =
            therm_slot_ != INT64_MIN && ref_off_slot_ != INT64_MIN &&
            ref_scale_slot_ != INT64_MIN &&
            frame_slot_ - therm_slot_     <= kThermMaxStaleSlots &&
            frame_slot_ - ref_off_slot_   <= kRefMaxStaleSlots &&
            frame_slot_ - ref_scale_slot_ <= kRefMaxStaleSlots;
        if (knownDfm17Layout && trio_fresh && have_therm_ && have_ref_off_ &&
            have_ref_scale_ && f_ref_scale_ > 0.0 && f_therm_ > f_ref_off_) {
            const double r =
                (f_therm_ - f_ref_off_) / f_ref_scale_ * kThermScaleOhms;
            // The derived resistance plus the two fitted constants the
            // conversion actually uses (scale + shunt) — but only on a frame
            // that measured one of the ratio's inputs (ch 0/3/4): the block
            // also runs when ch 1/2 arrive, and an r_ohm built there from
            // three stale counts would be a carried-forward value, not a
            // measurement of this frame.
            if (ch == 0 || ch == 3 || ch == 4) {
                accum_.addRawChannel("r_ohm", r);
                accum_.addRawChannel("cal_scale_ohm", kThermScaleOhms);
                            }
            // The gate and the emitted value are the SAME computation, so an
            // absurd count can trip the too-cold gate.
            const double t = dfmNtc8402TempC(r);
            if (t >= kMinTempC && t <= kMaxTempC) {
                accum_.temperature_c = float(t);
            }
        }
    }

    // ---- Detector observable (2): the serial-word structure -------------
    // The measured serial-word shape: leading nibble 0xC + 16-bit half +
    // half-index low nibble 0/1, on a slot above the analog/battery block.
    // Measured: ONLY the true serial slot (0xA) ever carried this shape in
    // any capture — every other high slot's words lead with 0 (see the
    // survey above), and the analog block's exponent nibbles never reach
    // this test because of the ch >= 6 bound. A slot is ESTABLISHED as the
    // structural serial slot when the shape either repeats on the same slot
    // (two independent frames — the same repetition idea our old promotion
    // guard used against the field-observed miscorrected-channel-id case)
    // or agrees with the idle-adjacency observable; a single sighting on
    // any other slot is held as a candidate and absorbed.
    // Deliberately NOT gated on a correction-free frame: measured on a real
    // 30 s field capture at good SNR, not one of the 88 accepted frames
    // decoded with zero FEC corrections, so a clean-frame-only update would
    // never fire in the field.
    const uint8_t marker = uint8_t(nib[1] & 0xF);
    const uint8_t tail = uint8_t(nib[6] & 0xF);
    const bool halfShape = ch >= 6 && marker == 0xC && tail <= 1;
    if (halfShape && ch != struct_ch_) {
        if ((idle_ch_ != 0 && ch == uint8_t(idle_ch_ + 1)) ||
            ch == struct_cand_) {
            struct_ch_ = ch;
            struct_cand_ = 0;
        } else {
            struct_cand_ = ch;
        }
    }

    // The serial rides the slot the detector identified: the rotation slot
    // after the idle slot, or the slot established by its own word
    // structure (both formulations name 0xA on every capture on file).
    const bool serialSlot =
        ch >= 6 && ((idle_ch_ != 0 && ch == uint8_t(idle_ch_ + 1)) ||
                    (struct_ch_ != 0 && ch == struct_ch_));
    if (!serialSlot) return;
#if SONDE_DECODER_TRUST_GATES
    // Trust gate (kSerialFrameMaxCorrections): a half from an untrusted CONF
    // block never publishes a value on its own. It may complete an assembly
    // that REPEATS the accepted serial (corroboration: a miscorrection cannot
    // reproduce the value that was sent), or one that waits hidden until a
    // second assembly repeats it; it never moves the serial slot, replaces a
    // trusted half or wipes an identity.
    const bool corroborateOnly = !serial_trust_;
#else
    const bool corroborateOnly = false;
#endif

    // Legacy 24-bit serial format (DFM-06 family), selected by a NONZERO
    // idle-word marker nibble — the CORROBORATED marker only: on an
    // established detector one sighting of a nonzero marker is held, never
    // acted on, and the interpretation flips only after a repeat (see the
    // idle-slot detector above). That gate matters asymmetrically: under the
    // legacy interpretation a genuine 0xC-marked half word READS AS a
    // disagreeing 24-bit serial and wipes the accumulated identity, so a
    // single miscorrected marker nibble must never reach this branch;
    // whereas under the modern interpretation a genuine legacy word merely
    // fails to parse and nothing is lost but time.
    //
    // Derivation, stated honestly: every measured 32-bit-serial unit
    // broadcasts an all-zero idle word (marker 0 — see the survey), while
    // the DFM-06 units this codebase has ever encoded idle with marker 8 on
    // slot 5. The project owns NO DFM-06 capture: the (idle 5, marker 8)
    // point is a synthetic fixture, and "nonzero marker => legacy format"
    // rests on that single corroborated point plus the measured zero-marker
    // complement. It is deliberately broad — any nonzero corroborated marker
    // on any idle slot selects legacy — because the project has no evidence
    // by which to narrow it, and it CANNOT be re-anchored or tightened
    // honestly without real DFM-06 captures; the corroboration gate above is
    // what keeps that breadth from being reachable by a single corrupted
    // nibble. A unit the rule misclassifies surfaces as a serial-format
    // mismatch (a 24-bit word never matches the half shape), not as a
    // forged serial.
    if (idle_marker_ != 0) {
        // The full 24-bit payload is the serial, rendered as 6 uppercase
        // hex digits. Accepted on first sight (the FEC already validated
        // it); a matching repeat confirms. The 24-bit serial format itself
        // is what identifies the DFM-06 generation, so the subtype IS
        // determined here.
        if (payload != 0) {
            char buf[8];
            std::snprintf(buf, sizeof(buf), "%06" PRIX32, uint32_t(payload & 0xFFFFFFu));
            if (corroborateOnly && accum_.serial != buf) return;
            if (!accum_.serial.empty() && accum_.serial != buf) {
                // Emitter changed (or the prior serial was a miscorrection):
                // nothing accumulated under the old serial may survive — see
                // invalidateForNewEmitter. The family facts (idle slot,
                // subtype) are re-learned from the new unit's own frames;
                // sn24_prev_ is set below from THIS frame, so a repeat of the
                // new serial still confirms on its next sighting.
                invalidateForNewEmitter();
                accum_.type = Type::DFM06; // determined by THIS frame's format
            }
            accum_.serial = buf;
            accum_.serial_confirmed = (payload == sn24_prev_);
            if (assemblies_ < UINT16_MAX) ++assemblies_;
            if (!accum_.serial_confirmed) {
                assemblies_agree_ = 1; // only this word vouches for the value
            } else if (assemblies_agree_ < UINT16_MAX) {
                ++assemblies_agree_;
            }
            accum_.type = Type::DFM06;
            accum_.subtype = "DFM06";
        }
        if (!corroborateOnly) sn24_prev_ = payload;
        return;
    }

    // Newer families: 16-bit halves of the 32-bit serial selected by the
    // half-index nibble (0 = high, 1 = low), marked 0xC — or unmarked on
    // slot 7/8 (a format relaxation for units that carry bare halves there;
    // it never IDENTIFIES the slot, which only the detector above may do).
    // The serial SLOT ID (the unit's "dfmcode") discriminates the config
    // generation, but ONLY the mapping we have corroborated ourselves may be
    // asserted: TWO independent ground-truth units carrying their serial on
    // slot 0xA (the sondes of the recordings dfm_real_serial_iq50k and
    // dfm_real_iq250k, thousands of frames each over their flights) are both
    // identified by SondeHub as DFM17 — note this CONTRADICTS the folk
    // channel->subtype table (which claims 0xA = DFM09; asserting that here
    // would trip SondeHub's temp->invalid_temp penalty for known
    // misidentifying uploaders). So: 0xA -> DFM17; every OTHER code has no
    // corroborated meaning to us and stays the generic Type::DFM — never a
    // guess.
    const bool halfFormat =
        marker == 0xC || (marker == 0x0 && (ch == 0x7 || ch == 0x8));
    if (!halfFormat) return;
#if SONDE_DECODER_TRUST_GATES
    if (corroborateOnly &&
        ((sn_ch_ != 0 && ch != sn_ch_) || tail > 1 ||
         (half_mask_ & half_trust_ & (1u << tail)) != 0)) {
        return;
    }
#endif

    if (ch != sn_ch_) {
        // Serial slot moved: any collected half belongs to another unit.
        sn_ch_ = ch;
        resetSerialHalves();
        sn32_have_ = false;
#if SONDE_DECODER_TRUST_GATES
        hidden_have_ = false;
#endif
    }
    const uint8_t hl = tail;
    if (hl > 1) {
        resetSerialHalves();
        return;
    }
    half_[hl] = uint16_t((payload >> 4) & 0xFFFF);
    half_mask_ |= uint8_t(1u << hl);
#if SONDE_DECODER_TRUST_GATES
    if (corroborateOnly) {
        half_trust_ = uint8_t(half_trust_ & ~(1u << hl));
    } else {
        half_trust_ = uint8_t(half_trust_ | (1u << hl));
    }
#endif
    if (half_mask_ != 0x3) return;
    resetSerialHalves(); // next assembly must collect both halves afresh
#if SONDE_DECODER_TRUST_GATES
    const bool trusted = half_trust_ == 0x3;
    half_trust_ = 0;
#endif

    const uint32_t sn = (uint32_t(half_[0]) << 16) | half_[1];
    if (sn == 0) return; // an all-zero assembly is not a serial

    if (assemblies_ < UINT16_MAX) ++assemblies_;
    char buf[16];
    std::snprintf(buf, sizeof(buf), "%" PRIu32, sn);
#if SONDE_DECODER_TRUST_GATES
    // Two assemblies agreeing, at least one with an untrusted half.
    const bool repeated = hidden_have_ && sn == hidden_sn_;
#else
    const bool repeated = false;
#endif
    if (sn32_have_ && sn == sn32_cand_) {
        // A later assembly matches the accepted serial: CONFIRMED.
        accum_.serial = buf;
        accum_.serial_confirmed = true;
        if (assemblies_agree_ < UINT16_MAX) ++assemblies_agree_;
#if SONDE_DECODER_TRUST_GATES
    } else if (!trusted && !repeated) {
        // Untrusted and unrepeated: hold it hidden, publish nothing.
        hidden_sn_ = sn;
        hidden_have_ = true;
        return;
#endif
    } else {
        if (sn32_have_) {
            // The assembly DISAGREES with the accepted serial: positive
            // evidence the emitter changed (frequency-reuse relaunch — no
            // retune fires, so reset() cannot save us), or the accepted
            // serial was itself a residual FEC miscorrection. Either way the
            // WHOLE accumulator is invalid, not just the serial field: the
            // old unit's position/PTU/subtype must not ride under the new
            // serial for even one frame (and a stale CONFIRMED flag must
            // never survive). Wipe everything, then re-seed only what THIS
            // frame proved: the serial channel it just decoded on. The
            // position refills from the very next DAT channels (a fresh
            // accumulator has no continuity baseline to hold them back).
            const uint8_t serial_channel = ch;
            invalidateForNewEmitter();
            sn_ch_ = serial_channel;
            struct_ch_ = serial_channel; // it just carried a full assembly —
                                         // the strongest structural evidence
            assemblies_ = 1;             // THIS frame's assembly survives
            accum_.type = Type::DFM;     // family proven by this frame's format
        }
        // First complete assembly (of this emitter). Accept it immediately
        // but unconfirmed: every nibble already passed the Hamming(8,4) FEC,
        // and noise-dominated frames were rejected upstream by
        // kMaxFrameCorrections, so repetition only guards against a residual
        // FEC miscorrection. Waiting for two matching assemblies costs ~4
        // visits of a ~10 s-period rotating channel (measured in the field),
        // i.e. ~40 s with NO serial at all — a 30 s capture could never name
        // the sonde.
        accum_.serial = buf;
        accum_.serial_confirmed = repeated; // a repeated hidden assembly is
                                            // already two agreeing ones
        assemblies_agree_ = repeated ? 2 : 1;
        sn32_cand_ = sn;
        sn32_have_ = true;
#if SONDE_DECODER_TRUST_GATES
        hidden_have_ = false;
#endif
    }

    // Subtype from the corroborated dfmcode (see the note above): a complete
    // 32-bit serial assembly on slot 0xA identifies the DFM17 generation.
    // Any other slot id leaves the type as-is (generic DFM).
    if (ch == 0xA) {
        accum_.type = Type::DFM17;
        accum_.subtype = "DFM17";
    }
}

// Snapshot of the CONF-structure detector for callers and tests: WHAT has
// been recognized and — the point — HOW MUCH corroboration stands behind it.
DFMConfigStatus DFMDecoder::configStatus() const {
    DFMConfigStatus s;
    s.idle_slot = idle_ch_;
    s.idle_marker = idle_marker_;
    s.idle_marker_candidate = marker_cand_;
    s.idle_marker_candidate_held = marker_cand_held_;
    // The identified serial slot: the established structural slot wins (it
    // has carried actual serial words); otherwise the idle-adjacency call.
    if (struct_ch_ != 0) {
        s.serial_slot = struct_ch_;
    } else if (idle_ch_ != 0 && idle_ch_ < 0xF) {
        s.serial_slot = uint8_t(idle_ch_ + 1);
    }
    s.legacy_serial = idle_marker_ != 0;
    s.generation_corroborated = !accum_.subtype.empty();
    s.idle_sightings = idle_visits_;
    s.serial_assemblies = assemblies_;
    s.serial_corroborations = assemblies_agree_;
    s.cycle_slots = cycle_slots_;
    s.cycle_confirmations = cycle_confirms_;
    if (accum_.serial_confirmed) {
        s.stage = DFMConfigStatus::Stage::SerialConfirmed;
    } else if (!accum_.serial.empty()) {
        s.stage = DFMConfigStatus::Stage::SerialAccepted;
    } else if (s.serial_slot != 0) {
        s.stage = DFMConfigStatus::Stage::SlotIdentified;
    } else {
        s.stage = DFMConfigStatus::Stage::Surveying;
    }
    return s;
}

// Shared back half: header check + block FEC + cross-frame accumulation on a
// 280-bit (post-Manchester) frame.
bool DFMDecoder::processFrame(const uint8_t* frameBits, Telemetry& out) {
    if (!headerMatches(frameBits)) return false;

    uint8_t conf[7];
    uint8_t dat1[13];
    uint8_t dat2[13];
    int confCorr = 0, dat1Corr = 0, dat2Corr = 0;
    if (!decodeBlock(frameBits, kConf, conf, confCorr)) return false;
    if (!decodeBlock(frameBits, kDat1, dat1, dat1Corr)) return false;
    if (!decodeBlock(frameBits, kDat2, dat2, dat2Corr)) return false;

    // Every codeword decoded, but too many needed correction: the frame is
    // noise-dominated and any of its "corrected" nibbles may be a
    // miscorrection carrying a confidently wrong position. Reject before it
    // can touch the accumulator (see kMaxFrameCorrections above).
    const int corrections = confCorr + dat1Corr + dat2Corr;
    if (corrections > kMaxFrameCorrections) return false;

    // Frame format proves the FAMILY only. Do not assert a subtype that was
    // never determined: the generic DFM tag is replaced by DFM06 iff the
    // old-format 24-bit serial shows up, and by DFM17 iff a 32-bit serial
    // assembles on channel 0xA — the one dfmcode->subtype mapping we have
    // corroborated against SondeHub ground truth (see handleConf; the folk
    // channel table is contradicted by that same ground truth, so no other
    // code is ever mapped).
    if (accum_.type == Type::Unknown) accum_.type = Type::DFM;
    // Raw measurement channels are strictly per-frame: only a count measured
    // by THIS frame's CONF block may ride out with this frame. The
    // accumulator carries them into `out` below, so clear before applying —
    // otherwise every subsequent frame would re-emit a stale channel.
    accum_.raw_channel_count = 0;
    // Apply only blocks under the per-block trust gate (see
    // kMaxBlockCorrections above); a withheld block's fields simply stay at
    // their previous accumulated values for this frame.
#if SONDE_DECODER_TRUST_GATES
    // Serial halves only from a correction-free CONF block of a clean frame
    // (kSerialFrameMaxCorrections).
    serial_trust_ = confCorr == 0 && corrections <= kSerialFrameMaxCorrections;
#endif
    if (confCorr <= kMaxBlockCorrections) handleConf(conf);
    if (dat1Corr <= kMaxBlockCorrections) applyDat(dat1);
    if (dat2Corr <= kMaxBlockCorrections) applyDat(dat2);

    // Header validated and every Hamming codeword decoded cleanly; hand out
    // the accumulated record (serial may still be empty while unconfirmed).
    out = accum_;
    out.crc_ok = true;
    // Raw frame bytes for the development capture (Telemetry::raw_frame_hex):
    // the full 280-bit post-Manchester frame packed MSB-first — 35 bytes =
    // 70 hex chars, well under the C ABI mirror's 1036-char capacity. The
    // bits are the RECEIVED frame, before Hamming correction: a capture is
    // for offline re-analysis, and replaying the FEC (corrections, gates,
    // miscorrection studies) needs the uncorrected bits. Written into the
    // caller's record only, never the accumulator, so a frame's bytes can
    // never ride forward onto a later frame; one clear+reserve of a fixed
    // 70-char string per emitted frame is the same per-frame cost the RS41
    // path already pays for its hex dump.
    static const char kHexDigits[] = "0123456789ABCDEF";
    out.raw_frame_hex.clear();
    out.raw_frame_hex.reserve(size_t(kFrameBits / 8) * 2);
    for (int i = 0; i < kFrameBits / 8; ++i) {
        uint8_t byte = 0;
        for (int b = 0; b < 8; ++b) {
            byte = uint8_t((byte << 1) | (frameBits[i * 8 + b] & 1));
        }
        out.raw_frame_hex.push_back(kHexDigits[byte >> 4]);
        out.raw_frame_hex.push_back(kHexDigits[byte & 0xF]);
    }
    // Is this a single-epoch snapshot, or a mix of two? The UTC channel
    // advances first and lat/lon/alt land over the following frames, so the
    // accumulator is TORN until each position channel has been applied under
    // the timestamp it is now being published with. Requiring a real clock
    // (>0) keeps a pre-date record — every epoch tag still 0 — from matching
    // an unset timestamp and reading as complete.
    // ...and did the whole fix assemble PROMPTLY? The epoch equality above
    // catches a position OLDER than the timestamp, but not one that is NEWER:
    // when the UTC channel is lost the clock stops while lat/lon/alt keep
    // landing, so the NEXT second's fix is stamped with the stale timestamp
    // and satisfies every test above. Bounding how long one fix may take to
    // assemble catches that, and — unlike a speed or rate test — a jet stream
    // cannot trip it. Measured across 7 flights: the tear population is
    // strictly separated from good frames by assembly age, with an EMPTY gap
    // (on one, 19,896 passing frames under 1 s carry ZERO tears; every one
    // of the 146 tears sits above it).
    //
    // Upper bound ONLY. A `>= time_slot_` floor was considered and rejected:
    // given the epoch-ms equality it can fire only when the sonde repeats a
    // timestamp VALUE across cycles (never observed), and its one live effect
    // would be to black out a GPS-holdover second entirely.
    constexpr int64_t kMaxEpochSpanSlots = 4; // 4 x 224 ms = 0.896 s < 1 s cycle
    // Unset slots (INT64_MIN) are excluded before subtracting, as in the PTU
    // staleness test: `INT64_MIN - time_slot_` is signed overflow (UBSan). No
    // output change: an unset slot implies !seen_lat_ / !seen_lon_ or
    // alt_epoch_ms_ == 0, which already fails the test below.
    const bool span_ok =
        time_slot_ != INT64_MIN && lat_slot_ != INT64_MIN &&
        lon_slot_ != INT64_MIN && alt_slot_ != INT64_MIN &&
        lat_slot_ - time_slot_ <= kMaxEpochSpanSlots &&
        lon_slot_ - time_slot_ <= kMaxEpochSpanSlots &&
        alt_slot_ - time_slot_ <= kMaxEpochSpanSlots;
    out.position_epoch_complete =
        accum_.timestamp_utc_ms > 0 && seen_lat_ && seen_lon_ &&
        lat_epoch_ms_ == accum_.timestamp_utc_ms &&
        lon_epoch_ms_ == accum_.timestamp_utc_ms &&
        alt_epoch_ms_ == accum_.timestamp_utc_ms &&
        span_ok;
    // Trust gates: an archive record needs the date, time, lat, lon and alt
    // each corroborated by two consistent values (a single value may be a
    // miscorrection the FEC could not see).
    if (gatesActive()) {
#if SONDE_DECODER_TRUST_GATES
        out.position_epoch_complete = out.position_epoch_complete &&
                                      date_confirmed_ && g_time_.confirmed &&
                                      g_lat_.confirmed && g_lon_.confirmed &&
                                      g_alt_.confirmed;
#endif
    }
    return true;
}

bool DFMDecoder::decodeBits(const uint8_t* bits, size_t len, Telemetry& out) {
    if (bits == nullptr) return false;

    // Direct path: `bits` already holds the 280-bit post-Manchester frame
    // (sync word 0x45CF at the front).
    if (len >= size_t(kFrameBits) && headerMatches(bits)) {
        return processFrame(bits, out);
    }

    // Raw path: Manchester-coded chip stream (2 chips per bit, 01 -> 1,
    // 10 -> 0, i.e. the second chip carries the bit value).
    if (len >= size_t(2 * kFrameBits)) {
        uint8_t frame[kFrameBits];
        for (int i = 0; i < kFrameBits; ++i) frame[i] = bits[2 * i + 1] & 1;
        return processFrame(frame, out);
    }

    return false;
}

bool DFMDecoder::decodeFrame(const uint8_t* bytes, size_t len, Telemetry& out) {
    // 35 packed bytes = 280 frame bits, MSB-first.
    if (bytes == nullptr || len < size_t(kFrameBits / 8)) return false;
    uint8_t bits[kFrameBits];
    for (int i = 0; i < kFrameBits; ++i) {
        bits[i] = (bytes[i >> 3] >> (7 - (i & 7))) & 1;
    }
    return processFrame(bits, out);
}

} // namespace sonde
