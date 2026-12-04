// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 Clive Blackledge
//
// Internal C++ data model for libsonde. Mirrors the C structs in sonde.h but
// as plain C++ types for use inside the decoder.

#ifndef SONDE_TYPES_H
#define SONDE_TYPES_H

#include <algorithm>
#include <cstdint>
#include <cstring>
#include <limits>
#include <string>
#include <vector>

namespace sonde {

// Sonde type enum (mirrors sonde_type in the C ABI).
enum class Type {
    Unknown,
    RS41,
    RS92,
    // Generic Graw DFM: the frame format identifies the FAMILY (0x45CF header,
    // Hamming(8,4), rotating channels) but carries no field that publicly and
    // reliably discriminates DFM09 from DFM17 (a field capture showed the
    // serial arriving on config channel 0xA from a unit SondeHub identifies
    // as DFM17, contradicting the folk channel->subtype table). Report DFM
    // unless the subtype is genuinely determined.
    DFM,
    DFM06,
    DFM09,
    DFM17,
    M10,
    M20,
    iMet4,
    iMet54,
    LMS6,
    Meisei,
    MRZ,
    MTS01,
    // AFSK lanes. iMet: an Intermet iMet-1-RS /
    // iMet-4 whose model the cadence votes have not decided yet (or whose
    // identity is quarantined); iMet1 / iMet4 are emitted only together with
    // the consensus-confirmed IMET-XXXXXXXX serial derived under that model.
    iMet,
    iMet1,
    // Meteolabor SRS-C50 (2400 baud AFSK). Local display only: the tracking
    // network has no Meteolabor manufacturer or model to publish it as.
    C50,
    // Amateur lanes: Horus Binary 4FSK, the
    // version established by the packet's own checksum and grammar, and the
    // openSTRATOkit tracker's 300 baud RTTY sentence.
    HorusV1,
    HorusV2,
    HorusV3,
    OpenStratoKit,
};

const char* typeName(Type t);
const char* typeShortName(Type t); // "RS41", "M10", ...

// Fully parsed telemetry from one sonde.
struct Telemetry {
    Type        type = Type::Unknown;
    std::string serial;
    // True once the serial has been independently verified: either it was read
    // from a CRC-protected frame (RS41/M10-class), or a repeated broadcast
    // produced the same value twice (DFM). An UNconfirmed serial is correct
    // whenever the FEC did its job, but a single FEC miscorrection could forge
    // it — so anything feeding a public database (SondeHub) must require this
    // flag; local display/keying may use the serial immediately.
    bool        serial_confirmed = false;
    // Detailed model as broadcast BY THE SONDE ITSELF, when the protocol
    // carries one — RS41 transmits its own type string ("RS41-SG"/"RS41-SGP"/
    // "RS41-SGM") in calconf subframe 0x21 (verified against a real off-air
    // capture: "RS41-SG" at flat calconf offset 0x218). DFM carries "DFM17"
    // iff the unit's broadcast serial-channel id (dfmcode) is 0xA — the one
    // mapping corroborated against SondeHub ground truth (two independent
    // units, both archived as DFM17) — and "DFM06" iff the old 24-bit
    // serial format shows up; every other dfmcode stays empty (generic DFM:
    // a guessed subtype is worse than none). Empty = not (yet) known: the
    // rotating broadcast hasn't arrived, or the subtype is genuinely
    // undetermined. Never inferred, only decoded.
    std::string subtype;
    double      frequency_hz = 0.0;

    int64_t     timestamp_utc_ms = 0;
    int         gps_week = 0;
    double      gps_tow_seconds = 0.0;

    double      latitude_deg = 0.0;
    double      longitude_deg = 0.0;
    double      altitude_meters = 0.0;

    double      speed_mps = 0.0;
    double      heading_deg = 0.0;
    double      climb_rate_mps = 0.0;

    // Optional physical measurements. "Never decoded" MUST be representable:
    // these default to quiet NaN, not 0.0f — 0 C / 0 % / 0 hPa / 0 V are all
    // plausible real readings (0 C at altitude, 0 % RH in the stratosphere,
    // 0 V on a dying battery), and anything downstream that uploads to a
    // public archive (SondeHub) omits a field exactly when it is NaN. A
    // decoder assigns a value ONLY when the frame genuinely carried one.
    float       temperature_c = std::numeric_limits<float>::quiet_NaN();
    float       humidity_pct = std::numeric_limits<float>::quiet_NaN();
    float       pressure_hpa = std::numeric_limits<float>::quiet_NaN();
    float       battery_v = std::numeric_limits<float>::quiet_NaN();
    // Dew point (deg C), derived from temperature + humidity via the Magnus
    // inversion implemented and unit-tested in rs41_calibration (dewPointC).
    // Same NaN convention. RS41 assigns it only after calibrated humidity is
    // finite; exactly 0 %RH leaves it NaN because dew point is undefined for
    // perfectly dry air.
    float       dew_point_c = std::numeric_limits<float>::quiet_NaN();
    // GNSS satellites used in the fix. Same honesty rule with an integer
    // encoding: -1 = never decoded (0 is a real, decoded "no satellites").
    // Uploaders must NEVER send sats < 4 to SondeHub — the server rejects
    // the ENTIRE frame on sats < 4, so a degraded fix must simply omit the
    // field.
    int         sats = -1;
    // Burst-kill countdown in seconds; 65535 = confirmed inactive, while -1
    // means the relevant calibration subframe is not yet known/trusted. See
    // CalibrationStore::burstTimerSeconds for how the offset was located and
    // for the standing caveat that only the INACTIVE sentinel has ever been
    // observed — the countdown behaviour is unverified.
    int         burst_timer_seconds = -1;

    uint32_t    frame_counter = 0;
    // Signal readouts follow the same rule: NATIVE NEVER WRITES THESE — no
    // decoder or demod path estimates SNR/RSSI, so they stay NaN ("not
    // measured") rather than a fake 0 dB / 0 dBm, and tests pin that. The
    // Android host attaches its own spectrum-measured in-band C/N to its
    // Kotlin-side copy of snr_db at the service layer (MeasuredCnTracker);
    // if a native estimator is ever added it must be an in-band C/N over the
    // decode bandwidth, never a peak-bin figure.
    float       snr_db = std::numeric_limits<float>::quiet_NaN();
    float       rssi_estimate = std::numeric_limits<float>::quiet_NaN();
    double      frequency_error_hz = 0.0;
    bool        crc_ok = false;

    // True iff the decoder accepted this frame only after RECEIVER-SIDE error
    // correction repaired it (M10/M20 single-byte syndrome repair — see
    // m10_decoder). A repaired frame passed every gate a clean frame must
    // pass, but its bytes are a reconstruction: hosts should display/archive
    // the repair status, and the decoder keeps serial_confirmed = false on
    // such frames so a possibly-forged serial can never reach SondeHub.
    // HONESTY NOTE: the M10 decoder currently records this fact only in its
    // own state (M10Decoder::lastFrameCorrected()/lastCorrectionOffset());
    // copying it onto the emitted Telemetry is a one-line change at the
    // decode site (m10_decoder.cpp decodeFrame / multi_demod.cpp), owned by
    // the decoder. Until that lands these stay at their defaults.
    bool        frame_corrected = false;
    // Frame offset of the repaired byte when frame_corrected; -1 otherwise.
    int         correction_offset = -1;

    // True iff position/altitude were REFRESHED under the timestamp this
    // record carries — i.e. the record is a single-epoch snapshot rather than
    // a mix of two.
    //
    // Protocols that pack a whole fix into one frame (RS41/M10-class) set this
    // on every valid frame. It exists for DFM, which spreads one GPS fix over
    // several frames: the UTC channel lands first and the position channels
    // follow over the next ~0.4 s, so a record emitted in between carries a
    // FRESH timestamp with a STALE position. That tear is invisible in the
    // values themselves — measured against the public archive it looked
    // exactly like a 1-second clock offset, and was misdiagnosed as one.
    //
    // Consumers that publish to an archive must require this flag; the live
    // UI deliberately does not (a torn record is still the best current fix
    // and updating at the full frame rate matters more on screen).
    bool        position_epoch_complete = false;

    // Optional hex dump of the decoded frame bytes. The development capture
    // wants the WHOLE frame here (it is what lets a flight recording be
    // re-analyzed offline: the RS41 calconf fragment — subframe index +
    // 16 data bytes — rides inside every frame, and M10/M20 checksum
    // validation/correction can be replayed from the raw bytes). The C ABI
    // mirror is sized for the largest known frame (RS41 extended, 518 bytes
    // = 1036 hex chars — see sonde.h). All three decoders now fill it: RS41
    // the whole frame (640 hex chars standard, calconf fragment included),
    // M10/M20 the bytes AS RECEIVED (pre-repair, so a repair can be replayed
    // or second-guessed offline), DFM the full 280-bit received frame
    // (70 hex chars, pre-FEC-correction).
    std::string raw_frame_hex;

    // Amateur payloads only (Horus Binary, openSTRATOkit RTTY); the defaults
    // mean "not an Amateur frame / not carried".
    //
    // payload_callsign: the payload's own callsign in full. Horus V3 and
    // openSTRATOkit transmit it; Horus V1 / V2 transmit payload_id and the
    // callsign comes from the payload-ID table (empty while the ID is
    // unassigned, in which case `serial` is the local placeholder
    // "HORUSV1-<id>" / "HORUSV2-<id>"). `serial` is otherwise this callsign.
    std::string payload_callsign;
    int         payload_id = -1;           // Horus V1: 0..255, V2: 0..65535
    int         baud_rate = 0;             // 100 (Horus), 300 (openSTRATOkit)
    // The transmitted time of day in seconds, -1 = unknown. Horus V3 keeps
    // its 86400 boundary value. timestamp_utc_ms dates it from the receiver
    // clock (nearest day) and stays 0 when that is not possible.
    int         time_of_day_seconds = -1;

    // Raw measurement channels (mirrors sonde_raw_channel in the C ABI): the
    // decoder's own pre-conversion sensor readings and the calibration
    // constants it actually converted them with, exposed for offline analysis.
    // Fixed storage — no allocation on the decode hot path. A channel is
    // emitted ONLY on the frame that measured it: decoders that accumulate
    // across frames must clear raw_channel_count at the start of every frame
    // so a stale count never rides forward.
    static constexpr int kMaxRawChannels = 12;
    struct RawChannel {
        char   name[24] = {};
        double value = 0.0;
    };
    RawChannel raw_channels[kMaxRawChannels] = {};
    int        raw_channel_count = 0;

    // Append one raw channel (silently dropped when full; `name` truncated to
    // fit the fixed key field, which every shared key is well under).
    void addRawChannel(const char* name, double value) {
        if (raw_channel_count >= kMaxRawChannels) return;
        RawChannel& c = raw_channels[raw_channel_count++];
        // Zero-padded and always terminated (what strncpy plus a terminator
        // gives), written so that a deliberate truncation is not a warning.
        const size_t len = std::min(std::strlen(name), sizeof(c.name) - 1);
        std::memset(c.name, 0, sizeof(c.name));
        std::memcpy(c.name, name, len);
        c.value = value;
    }
};

// Chase guidance state derived from user GPS + target telemetry.
struct ChaseState {
    double user_lat_deg = 0.0, user_lon_deg = 0.0, user_alt_meters = 0.0;
    double target_lat_deg = 0.0, target_lon_deg = 0.0, target_alt_meters = 0.0;
    double distance_meters = 0.0;
    double bearing_deg = 0.0;
    double relative_heading_deg = 0.0;
    double estimated_landing_lat_deg = 0.0;
    double estimated_landing_lon_deg = 0.0;
    double time_to_landing_seconds = 0.0;
    double confidence = 0.0;
};

// Frequency scan plan (mirrors sonde_scan_plan in the C ABI).
enum class ScanMode {
    Manual = 0, // stay on the frequency set via setFrequency/config
    Band   = 1, // sweep start..stop in step_hz increments, dwell_ms per step
};

struct ScanPlan {
    ScanMode mode = ScanMode::Manual;
    double   start_hz = 0.0;
    double   stop_hz  = 0.0;
    double   step_hz  = 0.0;
    double   dwell_ms = 0.0;
};

// Packet-radio frame (mirrors sonde_radio_symbols in the C ABI; additive,
// T-Display P4 CC1101): hard symbols captured after the radio's own sync
// match, one symbol per byte (0/1), transmission order, starting right after
// the type's registry header. Built and validated by the C ABI.
// Symbols after the registry header: RS41 312 / 510 bytes of a 320 / 518-
// byte frame; DFM 528 of the 560 Manchester chips.
constexpr int kRadioRs41MinBits = (320 - 8) * 8;
constexpr int kRadioRs41MaxBits = (518 - 8) * 8;
constexpr int kRadioDfmChips = 560 - 32;
struct RadioSymbols {
    Type     type = Type::Unknown;      // RS41 or DFM (the family)
    std::vector<uint8_t> sym;           // 0/1 per element, already de-inverted
    double   freq_error_hz = 0.0;       // carrier - listen frequency (0 = unknown)
    float    rssi_dbm = std::numeric_limits<float>::quiet_NaN();
    int64_t  time_us = 0;               // DFM frame-slot clock (us)
};

// Statistics for SONDE_EVENT_STATS.
struct DecoderStats {
    uint64_t dropped_samples = 0;
    uint64_t frames_decoded = 0;
    uint64_t frames_crc_ok = 0;
    double   frequency_error_hz = 0.0;
    // VESTIGIAL: nothing in the pipeline ever computes or assigns this — it
    // is copied around as its 0.0 default (context.cpp stats callback,
    // c_api). Kept for ABI shape only; consumers must not read meaning into
    // it. A real station-side SNR lives in the Android host, not here.
    double   snr_db = 0.0;
};

} // namespace sonde

#endif // SONDE_TYPES_H
