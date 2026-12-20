// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 Clive Blackledge
//
// libsonde — portable radiosonde decoder core, public C ABI.
//
// The supported surface of the library. Keep this header C-compatible and
// free of any platform, USB or UI dependency.
//
// Where the protocol facts come from: PROVENANCE.md.

#ifndef SONDE_H
#define SONDE_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ------------------------------------------------------------------ */
/* Versioning                                                          */
/* ------------------------------------------------------------------ */
/* 0.2.0: sonde_telemetry grew dew_point_c, frame_corrected,
 * correction_offset, and raw_frame_hex widened 768 -> 1040 to fit a full
 * RS41 extended frame (518 bytes = 1036 hex chars + NUL). Struct layout
 * changed: recompile every consumer. */
/* 0.3.0: sonde_telemetry grew payload_callsign, payload_id, baud_rate and
 * time_of_day_seconds AT ITS END (no existing field moved); sonde_type grew
 * the Horus and openSTRATOkit values; sonde_set_decoders gained the
 * SONDE_DECODERS_HORUS / SONDE_DECODERS_RTTY bits. */
/* 0.4.0: the numbers a caller hands over are checked at this boundary. Calls
 * that took any value before return -1, and change nothing, for a sample
 * rate, frequency, scan plan or demodulator rate outside its range, or a
 * bandwidth that is not a number ("Sample input" below and each function's
 * comment); sonde_context_create returns NULL for a configuration it cannot
 * work with. Sample values are no longer taken as they come where a decoder
 * cannot use them: see sonde_push_iq and sonde_push_fm_audio (FM audio
 * outside -32768 <= x < 32768 is clipped to that range by the reference
 * profile). In a build with C++ exceptions a call that runs out of memory
 * reports it ("When memory runs out"). New: the SONDE_MIN_... and
 * SONDE_MAX_... macros that name the
 * ranges; the tag of `enum sonde_type` (the typedef is unchanged); a sample
 * rate of exactly 0 on an IQ push means sonde_config.input_sample_rate. No
 * struct layout or enum value changed. */
/* 0.4.1: an iMet record pairs its GPS packet with the PTU packet that
 * follows it, so its IMET- serial is the one the tracking network derives.
 * No declaration in this header changed. */
#define SONDE_API_VERSION_MAJOR 0
#define SONDE_API_VERSION_MINOR 4
#define SONDE_API_VERSION_PATCH 1

/* ------------------------------------------------------------------ */
/* Opaque context                                                      */
/* ------------------------------------------------------------------ */
typedef struct sonde_context_s* sonde_context;

/* ------------------------------------------------------------------ */
/* Sonde types                                                         */
/* ------------------------------------------------------------------ */
typedef enum sonde_type {
    SONDE_TYPE_UNKNOWN = 0,
    SONDE_TYPE_RS41,
    SONDE_TYPE_RS92,
    SONDE_TYPE_DFM06,
    /* Never reported: no decoder assigns it (see SONDE_TYPE_DFM below). The
     * value stays because the ones after it are ABI, and it is accepted as
     * an input type by sonde_push_radio_symbols like the other DFM values. */
    SONDE_TYPE_DFM09,
    SONDE_TYPE_DFM17,
    SONDE_TYPE_M10,
    SONDE_TYPE_M20,
    SONDE_TYPE_IMET4,
    SONDE_TYPE_IMET54,
    SONDE_TYPE_LMS6,
    SONDE_TYPE_MEISEI,
    SONDE_TYPE_MRZ,
    SONDE_TYPE_MTS01,
    /* Generic Graw DFM: family identified by the air interface, generation
     * not determined. The DFM decoder reports this until the frames show
     * the generation: SONDE_TYPE_DFM06 once a serial in the old 24-bit
     * format is seen, SONDE_TYPE_DFM17 once a 32-bit serial assembles on
     * configuration channel 0xA. It never reports SONDE_TYPE_DFM09: the
     * frames carry nothing that tells a DFM09 from a DFM17. Appended so
     * existing enum values stay stable. */
    SONDE_TYPE_DFM,
    /* AFSK lanes (sonde_set_decoders, SONDE_DECODERS_AFSK; appended, existing
     * values unchanged). IMET: an Intermet iMet-1-RS / iMet-4 whose model is
     * not decided yet, or whose identity is quarantined; such telemetry has
     * an empty serial and serial_confirmed = 0. IMET1 and the existing IMET4
     * appear only together with the consensus-confirmed "IMET-XXXXXXXX"
     * serial. SRSC50: Meteolabor SRS-C50, serial "SC50" + four hex digits;
     * local display only (SondeHub has no Meteolabor type). */
    SONDE_TYPE_IMET,
    SONDE_TYPE_IMET1,
    SONDE_TYPE_SRSC50,
    /* Amateur lanes (sonde_set_decoders, SONDE_DECODERS_HORUS /
     * SONDE_DECODERS_RTTY; appended, existing values unchanged). Horus Binary
     * 100 baud 4FSK: the version is established by the packet's own checksum
     * and grammar. OPENSTRATOKIT: the openSTRATOkit tracker's 300 baud RTTY
     * sentence. These are not radiosondes: SondeHub takes them on its
     * separate Amateur API, keyed by the payload callsign (see the
     * payload_* fields of sonde_telemetry). */
    SONDE_TYPE_HORUS_V1,
    SONDE_TYPE_HORUS_V2,
    SONDE_TYPE_HORUS_V3,
    SONDE_TYPE_OPENSTRATOKIT,
} sonde_type;

/* ------------------------------------------------------------------ */
/* Configuration                                                       */
/* ------------------------------------------------------------------ */

/* Complex sample format pushed into the decoder. The Airspy path produces
 * interleaved float IQ; the CLI replay path may push int16 IQ or FM audio.
 * A sonde_config whose sample_format holds any other value gives no context
 * (sonde_context_create returns NULL). */
typedef enum {
    SONDE_SAMPLE_FLOAT32_IQ = 0, /* interleaved float I,Q (count = complex) */
    SONDE_SAMPLE_INT16_IQ   = 1, /* interleaved int16 I,Q (count = complex) */
} sonde_sample_format;

typedef struct {
    /* Worker thread: 1 = run DSP on an internal worker thread (default for
     * streaming use); 0 = process synchronously inside sonde_push_*. */
    int          use_worker_thread;
    /* The sample rate, in Hz, of an IQ push that passes 0 as its own rate
     * (sonde_push_iq, sonde_push_iq_retained); a push that names a rate uses
     * that one. A number within SONDE_MIN_SAMPLE_RATE_HZ ..
     * SONDE_MAX_SAMPLE_RATE_HZ. */
    double       input_sample_rate;
    /* The frequency to decode, in Hz, until sonde_set_frequency or
     * sonde_set_scan_targets names another. A number within
     * 0 .. SONDE_MAX_FREQUENCY_HZ. */
    double       center_frequency_hz;
    sonde_sample_format sample_format;
    /* Decode all known sonde types when nonzero; otherwise only enabled ones. */
    int          enable_all_decoders;
    int          enable_rs41;
} sonde_config;

/* A scan plan: a set of frequency windows the detector sweeps when not locked.
 * mode SONDE_SCAN_MANUAL tunes once to center_frequency_hz and stays. */
typedef enum {
    SONDE_SCAN_MANUAL = 0,
    SONDE_SCAN_BAND   = 1,
} sonde_scan_mode;

typedef struct {
    sonde_scan_mode mode;
    double          start_hz;
    double          stop_hz;
    double          step_hz;       /* tune step while sweeping */
    double          dwell_ms;      /* time per step before moving on */
} sonde_scan_plan;

/* ------------------------------------------------------------------ */
/* Telemetry & chase output                                            */
/* ------------------------------------------------------------------ */

/* Raw measurement channels: the decoder's own pre-conversion sensor
 * readings (oscillator counts, reference counts, derived resistances) and
 * the calibration constants actually used to convert them, exposed for
 * offline analysis (e.g. temperature curve-fitting from a dev capture).
 * Keys are shared across protocols so captures are comparable:
 *   "therm"       raw air-temperature sensor measurement
 *   "ref_offset"  offset / low reference channel
 *   "ref_scale"   scale / high reference channel
 *   "humid"       raw humidity sensor measurement
 *   "press"       raw pressure sensor measurement
 *   "r_ohm"       thermistor resistance derived by the decoder
 *   "cal_*"       calibration constants used in the conversion
 * Keys of one protocol:
 *   "hdop"                  SRS-C50: horizontal dilution of precision, on a
 *                           frame that carried GPS quality
 *   "c50_type_code"         SRS-C50: the type code the sonde transmits
 *   "horus_corrected_bits"  Horus Binary: bits the error correction changed
 *                           in this packet
 *   "horus_via"             Horus Binary v3, only when the packet carries
 *                           it: 0 normal, 1 not for upload to a hub, 2..7
 *                           reserved
 * Keys of the development tap (sonde_set_failed_frame_capture), on its
 * records of type SONDE_TYPE_UNKNOWN with crc_ok = 0 and on no other:
 *   "failed_frame_len"       length of the M10/M20 frame, bytes
 *   "failed_computed_check"  check value computed over the frame
 *   "failed_stored_check"    check value the frame carried
 *   "failed_repair"          0 no repair tried, 1 no single-byte error
 *                            explains the difference (or several do), 2 a
 *                            repair was found and refused
 *   "failed_refused_offset"  byte offset of the refused repair; absent
 *                            when there was none
 * A channel appears ONLY on the telemetry frame that measured it — never
 * carried forward — and only when the decoder genuinely computed it.
 *
 * BRIDGED KEYS (appended by the C ABI copy in c_api.cpp, mirroring the
 * first-class sonde_telemetry fields of the same names), for a consumer
 * that forwards only this generic name/value array. Redundant with the
 * struct fields by design.
 *   "dew_point_c"        only when finite
 *   "frame_corrected"    1.0, only on a repaired frame
 *   "correction_offset"  repaired byte's frame offset, only with the above
 *   "burst_timer"        RS41 countdown; 65535 = confirmed inactive; absent
 *                        until the timer subframe is CRC-confirmed */
#define SONDE_MAX_RAW_CHANNELS 12
typedef struct {
    char   name[24];   /* NUL-terminated ASCII key, e.g. "therm" */
    double value;
} sonde_raw_channel;

typedef struct {
    sonde_type type;
    char       serial[16];          /* NUL-terminated, e.g. "N1234567" */
    /* 1 once the serial is verified (CRC-protected frame, or a repeated
     * broadcast matched a prior assembly — DFM). 0 = present-but-unconfirmed:
     * fine for local display/keying, but uploads to public databases
     * (SondeHub) MUST require serial_confirmed — a wrong serial pollutes a
     * shared record. */
    int        serial_confirmed;
    /* Detailed model as broadcast BY THE SONDE ITSELF, when the protocol
     * carries one (RS41 transmits "RS41-SG"/"RS41-SGP"/"RS41-SGM" in calconf
     * subframe 0x21). NUL-terminated; empty string = not (yet) known. Never
     * guessed from a table of channel codes, because a guessed subtype
     * poisons public databases. DFM: empty until the frames show the
     * generation, then "DFM06" or "DFM17" together with the type of the same
     * name (see SONDE_TYPE_DFM); never "DFM09". */
    char       subtype[16];
    double     frequency_hz;
    /* Time */
    int64_t    timestamp_utc_ms;    /* Unix epoch milliseconds (from GPS) */
    int        gps_week;
    double     gps_tow_seconds;     /* GPS time of week, seconds */
    /* Position (WGS84) */
    double     latitude_deg;
    double     longitude_deg;
    /* Height as the sonde gives it; the library applies no geoid correction
     * to any type. RS41: above the WGS84 ellipsoid (computed from the ECEF
     * position it transmits). SRS-C50: above the geoid. Every other type:
     * the height in its frame, passed on as transmitted. */
    double     altitude_meters;
    /* Motion. The AFSK and amateur types report NaN for a quantity the frame
     * did not carry: iMet basic GPS packets and the SRS-C50 have no velocity,
     * Horus Binary never has a heading and has speed and climb rate only
     * where the packet carries them, and openSTRATOkit has none of the
     * three. Every other type always fills all three. */
    double     speed_mps;           /* horizontal ground speed */
    double     heading_deg;         /* 0..360 */
    double     climb_rate_mps;      /* +up */
    /* PTU. Quiet NaN = "not decoded" (the sonde/frame carried no such
     * measurement, or calibration is not yet available). Consumers MUST
     * require isfinite() before display/upload: a literal 0.0 here is a real
     * measured zero, never a placeholder, while infinity is also invalid. */
    float      temperature_c;   /* degrees C, NaN when absent */
    float      humidity_pct;    /* percent RH, NaN when absent */
    float      pressure_hpa;    /* hPa, NaN when absent */
    float      battery_v;       /* volts, NaN when absent */
    /* Dew point (degrees C, NaN when absent), Magnus inversion of
     * temperature + humidity (rs41_calibration dewPointC). RS41 assigns it
     * only after calibrated humidity is finite; at exactly 0 %RH it remains
     * NaN because dew point is undefined. */
    float      dew_point_c;
    /* GNSS satellites used in the fix; -1 = not decoded (0 is a real,
     * decoded "no satellites"). Uploaders MUST NOT send sats < 4 to
     * SondeHub: the server rejects the whole frame on sats < 4 — omit the
     * field instead. */
    int        sats;
    /* Bookkeeping / signal. snr_db / rssi_estimate follow the same NaN =
     * "not measured" convention. */
    uint32_t   frame_counter;
    float      snr_db;
    float      rssi_estimate;
    double     frequency_error_hz;
    int        crc_ok;
    /* Non-zero iff the decoder accepted this frame only after receiver-side
     * error correction repaired it (M10/M20 single-byte syndrome repair).
     * A repaired frame passed every gate a clean frame must pass, but its
     * bytes are a reconstruction: hosts should surface/archive the repair
     * status. serial_confirmed is always 0 on such frames. Set by the
     * M10/M20 decoder; 0 for every other type. */
    int        frame_corrected;
    /* Frame offset of the repaired byte when frame_corrected; -1 otherwise. */
    int        correction_offset;
    /* Non-zero iff position/altitude were refreshed under the timestamp this
     * record carries, i.e. it is a single-epoch snapshot rather than a mix of
     * two. Always set for protocols that pack a whole fix into one frame;
     * meaningful for DFM, which spreads one fix over several frames. Anything
     * publishing to an archive must require it. */
    int        position_epoch_complete;
    /* Optional raw frame, hex-encoded (may be empty). Sized for the largest
     * known frame so a FULL frame always fits: RS41 extended (XDATA) frames
     * are 518 bytes = 1036 hex chars, + NUL, rounded to 1040 (M10 at 101
     * bytes and M20 at 70 fit as well). The development capture treats this
     * as the
     * whole-frame record that lets a flight be re-analyzed offline — RS41
     * calconf fragments and M10/M20 checksum behavior are recoverable from
     * it. RS41, DFM and M10/M20 emit their whole frame here. */
    char       raw_frame_hex[1040];
    /* Raw measurement channels for THIS frame (see sonde_raw_channel above).
     * raw_channel_count entries are valid; 0 = the frame carried none. */
    sonde_raw_channel raw_channels[SONDE_MAX_RAW_CHANNELS];
    int               raw_channel_count;
    /* Amateur payloads (0.3.0; appended, so every earlier field keeps its
     * offset). Meaningful for SONDE_TYPE_HORUS_V1 / _V2 / _V3 and
     * SONDE_TYPE_OPENSTRATOKIT; every other type reports "", -1, 0, -1.
     *
     * payload_callsign: the payload's own callsign IN FULL (NUL-terminated,
     * up to 64 characters of [A-Za-z0-9-/_]). Horus V3 and openSTRATOkit
     * transmit it. Horus V1 / V2 transmit only payload_id; the callsign then
     * comes from the payload-ID table (sonde_set_horus_payload_ids) and is
     * empty while the ID is unassigned. `serial` above holds the first 15
     * characters of the callsign, or the local placeholder "HORUSV1-<id>" /
     * "HORUSV2-<id>" for an unassigned ID: an uploader must take the
     * identity from payload_callsign, and must not upload a frame without
     * one.
     * payload_id: Horus V1 0..255, V2 0..65535; -1 otherwise.
     * baud_rate: 100 (Horus Binary) or 300 (openSTRATOkit); 0 otherwise.
     * time_of_day_seconds: the transmitted UTC time of day, -1 = unknown
     * (Horus V3 keeps its 86400 boundary value). The packets carry no date:
     * timestamp_utc_ms is this time on the day nearest the receiver's clock,
     * or 0 when the time is unknown or the clock reads before 2000.
     * raw_frame_hex is the checksum-protected original: the Horus packet
     * (22 / 32 / 48 / 64 / 96 / 128 bytes), or the ASCII bytes of the RTTY
     * sentence. SondeHub's Amateur entry is built from that original, not
     * from the fields above.
     * The modulation an uploader reports follows from the type: "Horus
     * Binary" or "RTTY". */
    char       payload_callsign[65];
    int        payload_id;
    int        baud_rate;
    int        time_of_day_seconds;
} sonde_telemetry;

typedef struct {
    /* User / chase vehicle */
    double user_lat_deg, user_lon_deg, user_alt_meters;
    /* Target */
    double target_lat_deg, target_lon_deg, target_alt_meters;
    /* Derived */
    double distance_meters;
    double bearing_deg;            /* user -> target, true */
    double relative_heading_deg;   /* relative to user heading */
    /* Prediction (linear descent + wind drift extrapolation) */
    double estimated_landing_lat_deg;
    double estimated_landing_lon_deg;
    double time_to_landing_seconds;
    double confidence;             /* 0..1 */
} sonde_chase_state;

/* Snapshot of one parallel decode chain for sonde_get_scan_chains. */
typedef struct {
    double   frequency_hz;        /* the chain's decode target */
    int      ever_locked;         /* 1 once the chain has produced >= 1
                                   * CRC-valid frame since it was created */
    uint64_t frames_decoded;      /* CRC-valid frames decoded by this chain */
    uint64_t samples_since_valid; /* input samples of signal time elapsed
                                   * since the chain's last CRC-valid frame
                                   * (or creation). Counts EVERY pushed block,
                                   * including blocks whose passband did not
                                   * cover the chain's target: a chain parked
                                   * out of band hears nothing and must go
                                   * stale like any other, or the policy layer
                                   * would keep it alive forever. */
    double   seconds_since_valid; /* same interval in signal-time seconds */
} sonde_scan_chain;

/* Snapshot of one tracked target for sonde_get_active_targets. */
typedef struct {
    sonde_type type;
    char       serial[16];
    double     frequency_hz;
    double     latitude_deg;
    double     longitude_deg;
    double     altitude_meters;
    double     snr_db;
    int64_t    last_updated_utc_ms;
} sonde_target_info;

/* ------------------------------------------------------------------ */
/* Events                                                              */
/* ------------------------------------------------------------------ */
typedef enum {
    SONDE_EVENT_SIGNAL      = 0, /* candidate signal / peak detected */
    SONDE_EVENT_FRAME       = 1, /* raw decoded frame (+ crc status) */
    SONDE_EVENT_TELEMETRY   = 2, /* fully parsed telemetry */
    SONDE_EVENT_STATS       = 3, /* decoder statistics */
    SONDE_EVENT_LOST_TARGET = 4, /* reserved: never sent, the library does
                                  * not age targets out (see
                                  * sonde_get_active_targets) */
    SONDE_EVENT_PREDICTION  = 5, /* landing prediction update */
    /* A target that had been surfacing under a provisional "<TYPE>-<kHz>kHz"
     * id has revealed its real serial. The provisional entry is already gone;
     * `serial` is the real one and `previous_serial` the retired id, so a host
     * keeping serial-keyed state (flight tracks) can migrate it instead of
     * stranding it. Fires once per adoption. APPEND new events below -- these
     * values are ABI. */
    SONDE_EVENT_TARGET_RENAMED = 6,
} sonde_event_type;

typedef struct {
    sonde_event_type type;
    enum sonde_type  sonde_type;
    /* The telemetry's serial: never NULL on an event that carries telemetry
     * (TELEMETRY and TARGET_RENAMED, the two the library sends today), and
     * the empty string while the sonde has no serial yet. NULL on an event
     * without telemetry. */
    const char*      serial;
    /* Valid for TELEMETRY / FRAME / PREDICTION: */
    const sonde_telemetry*  telemetry;   /* points at internal storage */
    const sonde_chase_state* chase;      /* points at internal storage */
    /* Valid for STATS: */
    double frequency_error_hz;
    double snr_db;
    uint64_t dropped_samples;
    uint64_t frames_decoded;
    /* Valid for TARGET_RENAMED: the retired provisional id. NULL on every
     * other event. Never a real serial -- and never routed into `serial`,
     * because a provisional id is not a serial and must not reach SondeHub. */
    const char* previous_serial;
} sonde_event;

typedef void (*sonde_event_cb)(const sonde_event* evt, void* user);

/* ------------------------------------------------------------------ */
/* Lifecycle                                                           */
/* ------------------------------------------------------------------ */

/* Returns a sensible default config: worker thread on, float32 IQ, RS41
 * enabled, input_sample_rate 3 MS/s, center_frequency_hz 403 MHz. */
void            sonde_config_defaults(sonde_config* cfg);

/* Create a context from *cfg; a NULL cfg means the defaults above. Returns
 * NULL, and creates nothing, when sample_format is not one of the
 * sonde_sample_format values, when input_sample_rate is not a number within
 * SONDE_MIN_SAMPLE_RATE_HZ .. SONDE_MAX_SAMPLE_RATE_HZ, when
 * center_frequency_hz is not a number within 0 .. SONDE_MAX_FREQUENCY_HZ, or
 * when memory runs out ("When memory runs out" below). */
sonde_context   sonde_context_create(const sonde_config* cfg);
/* A worker-backed context drains queued work and waits for an in-flight
 * callback. Do not call from that context's own callback: a worker cannot
 * synchronously join itself. For a synchronous context, callers must exclude
 * concurrent API/callback execution. Hand destruction to an owner thread. */
void            sonde_context_destroy(sonde_context ctx);

/* Set/clear the event callback. Safe to call before streaming starts. */
void            sonde_set_event_callback(sonde_context ctx,
                                         sonde_event_cb cb, void* user);

/* When memory runs out. Everything in this paragraph, and every "-1 (or
 * NULL) when memory runs out" in this header, holds only in a build with C++
 * exceptions, which is what a host compiler gives unless told otherwise. In
 * such a build a call that cannot get the memory it needs returns its error
 * value and no exception leaves the library: sonde_context_create returns
 * NULL, the functions that return int return -1, and the two that fill an
 * array return 0. In a build without C++ exceptions (-fno-exceptions, the
 * ESP-IDF default) none of it applies: a failed allocation ends the program
 * inside the call, no call returns an error for it, and no context is ever
 * marked failed.
 *  - A setter that returns -1 for this reason has changed nothing. (The
 *    comment of each function that returns int lists the values it
 *    refuses; the -1 of this paragraph comes on top for all of them.)
 *  - A context with a worker thread is as it was before a push that returns
 *    -1 for this reason: what failed was the copy for the worker's queue.
 *    Memory that runs out on the worker thread itself, while it decodes,
 *    ends the program in every build.
 *  - A context without a worker thread works inside the push. A push that
 *    returns -1 for this reason stopped somewhere inside it: while the
 *    input was converted or copied, before any decoder ran, or with the
 *    decoders part-way through a block. The library does not tell which,
 *    so in every such case the context has FAILED (a smaller block cannot
 *    be tried again on it): from then on every call that takes samples or
 *    symbols, and every function that returns int and changes a setting,
 *    returns -1 and does nothing (sonde_push_iq_retained still runs its
 *    release). sonde_set_event_callback, which returns nothing, still
 *    replaces the callback, to no effect: nothing decodes any more. The
 *    snapshot calls still answer with what was known. All that is left to
 *    do with such a context is sonde_context_destroy. An exception thrown
 *    out of the event callback during such a push has the same effect. */

/* ------------------------------------------------------------------ */
/* Sample input                                                        */
/* ------------------------------------------------------------------ */

/* The sample rates the push functions take, in Hz, bounds included. A push
 * whose rate is not a number or lies outside this range returns -1 and
 * processes nothing (everything a decoder derives from the rate is an
 * integer conversion that has no defined result for such a rate). A rate
 * inside the range is accepted even when no enabled decoder can work at it
 * (each needs a few samples per symbol of its own modulation), and such
 * samples are ignored. */
#define SONDE_MIN_SAMPLE_RATE_HZ 1000.0
#define SONDE_MAX_SAMPLE_RATE_HZ 100000000.0

/* The same for the other numbers a caller hands over; the comment of each
 * function has its exact rule.
 *  - A frequency to decode (sonde_config.center_frequency_hz,
 *    sonde_set_frequency, a scan target, start_hz and stop_hz of a band scan
 *    plan) is a number from 0 to SONDE_MAX_FREQUENCY_HZ.
 *  - The centre of a pushed buffer is a number of at most
 *    SONDE_MAX_FREQUENCY_HZ in magnitude; one that is not above 0 means that
 *    no centre is given.
 *  - A band scan plan has a step of at most SONDE_MAX_FREQUENCY_HZ, a ratio
 *    (stop_hz - start_hz) / step_hz of at most SONDE_MAX_SCAN_STEPS, and a
 *    dwell of at most SONDE_MAX_SCAN_DWELL_MS.
 *  - A demodulator rate is 0 (the default) or within
 *    SONDE_MIN_DEMOD_RATE_HZ .. SONDE_MAX_DEMOD_RATE_HZ.
 * A call with a value that is not a number or outside its range returns -1
 * and changes nothing; sonde_context_create returns NULL. */
#define SONDE_MAX_FREQUENCY_HZ   1.0e12
#define SONDE_MAX_SCAN_STEPS     1000000.0
#define SONDE_MAX_SCAN_DWELL_MS  3600000.0
#define SONDE_MIN_DEMOD_RATE_HZ  8000.0
#define SONDE_MAX_DEMOD_RATE_HZ  1000000.0

/* Push complex IQ samples. `count` is the number of COMPLEX samples; the
 * buffer must hold count*2 elements of the configured sample_format.
 * center_frequency_hz is the frequency the buffer is centred on. A value that
 * is not above 0 means none is given: the buffer is then taken to be centred
 * on the frequency being decoded. It must be a number of at most
 * SONDE_MAX_FREQUENCY_HZ in magnitude.
 * sample_rate is the rate of this buffer; exactly 0 means the context's
 * configured input_sample_rate. Either way the rate must lie within
 * SONDE_MIN_SAMPLE_RATE_HZ .. SONDE_MAX_SAMPLE_RATE_HZ: otherwise the call
 * returns -1 and nothing is processed. Returns -1 also for a null context or
 * buffer, for count == 0, when memory runs out and for a context that has
 * failed ("When memory runs out" above); 0 when the samples were taken.
 * Sample values: float samples are meant to lie within full scale,
 * |I|,|Q| <= 1. A sample that is not a number, or an infinity, costs the
 * signal around it. The receiver notices at the end of the pushed block:
 * what is lost runs from the sample to the end of that block, plus the
 * moment the channel filter takes to fill again (it is restarted, as after
 * a retune). So the loss grows with the size of the push: a caller that
 * pushes a second at a time loses up to a second for one such sample. When
 * the sample is among the last of its block (within the last decimation
 * step of the receiver's first filter), it is the following block that is
 * lost in this way. Decoding resumes with the block after the lost one. A
 * finite sample far beyond full scale is taken as it is and disturbs the
 * receiver's DC estimates, which can cost seconds of signal; one so large
 * that a product of two samples exceeds a float (beyond about 1e19 times
 * full scale) is treated like an infinity.
 * How a stream is cut into blocks matters to the result: parts of the
 * receiver work on the block in hand, so the same samples pushed in blocks
 * of another size are not processed identically. The result is repeatable
 * for the same sequence of block sizes; on a marginal signal the number of
 * frames decoded can differ by some frames between one block size and
 * another.
 * sonde_push_fm_audio does not depend on the block size in this way.
 * Embedded numeric profile: float samples must stay within ADC full
 * scale, |I|,|Q| <= 1 (CU8 converted as (x - 127.4) / 128 always does); its
 * integer CIC front end is sized for that range, and takes a sample that is
 * not a number as some value far beyond it. */
int sonde_push_iq(sonde_context ctx,
                  const void* complex_samples,
                  size_t count,
                  double sample_rate,
                  double center_frequency_hz);

/* The release callback of sonde_push_iq_retained: called exactly once, with
 * the `user` pointer of that push, when the library no longer reads the
 * buffer. It must not throw and must not call any function on the context
 * the buffer was pushed to; in particular it cannot destroy that context
 * (it may run on the context's worker thread, also while the context is
 * being destroyed, or inside a later push on the thread that makes it). */
typedef void (*sonde_iq_release_cb)(void* user);

/* Push float32 IQ that the library reads in place instead of copying it for
 * the worker's queue (sonde_push_iq copies; the two can be mixed on one
 * context). For a caller that already keeps its sample buffers alive, such
 * as a pool of capture buffers.
 *
 * complex_samples: count pairs of floats (I, Q), 2 * count floats in all.
 *     The buffer must stay valid and unchanged until release(user) has been
 *     called.
 * sample_rate, center_frequency_hz: as for sonde_push_iq, a rate of exactly
 *     0 included.
 * release, user: release(user) is called exactly once for every call that
 *     passes a release function, whatever the outcome: after the samples
 *     were decoded, when the overrun policy sheds the block, when the
 *     context is destroyed with the block still queued, and also when the
 *     call itself returns -1 (invalid input, memory that ran out, a context
 *     that has failed). Where and when: before this call returns, on the
 *     calling thread (a refused call, or a context without a worker); on
 *     the worker thread, after it decoded the block; inside a later push,
 *     on the thread that makes it, when that push overruns the queue and
 *     this block is among those shed (with one pushing thread that is the
 *     same thread, some calls later); or inside sonde_context_destroy.
 *
 * Returns 0 when the block was accepted, -1 when it was not. The cases of
 * -1: a NULL ctx or buffer, count == 0 or too large for a buffer to hold, a
 * context whose sample_format is not SONDE_SAMPLE_FLOAT32_IQ, a rate or
 * centre frequency sonde_push_iq would refuse, memory that ran out, a
 * failed context ("When memory runs out" above); in all of these
 * release(user) has run by the time the call returns. A NULL release is
 * refused with -1 as well, and then nothing was taken over and nothing is
 * called.
 *
 * Threading: as for the other sample-input calls, the caller makes sure
 * the context is not destroyed while this call runs. */
int sonde_push_iq_retained(sonde_context ctx, const float* complex_samples,
                            size_t count, double sample_rate,
                            double center_frequency_hz,
                            sonde_iq_release_cb release, void* user);

/* Count the values of a float buffer that are at or beyond the rails of a
 * full-scale input: abs(x) >= 0.99f. A NaN is not counted; either infinity
 * is. float_count is the number of floats (two per complex sample), not of
 * pairs. Returns the count, 0 for a NULL buffer. It needs no context, reads
 * only, and may be called from any thread. */
size_t sonde_count_clipped_floats(const float* samples, size_t float_count);

/* Decimation factors of sonde_centered_afsk_process: for each of its two
 * outputs the length of the first averaging stage and of the second. Each
 * is >= 1, and first * second of one output is <= INT_MAX. */
typedef struct {
    int imet_first, imet_second, c50_first, c50_second;
} sonde_centered_afsk_config;

/* What sonde_centered_afsk_process carries from one call to the next: for
 * each output the running sum and fill count of both stages. All zero to
 * start a stream, or to start again after a change of factors; otherwise
 * only the function writes it. One caller owns each state. */
typedef struct {
    float imet_re, imet_im, c50_re, c50_im;
    float imet_second_re, imet_second_im, c50_second_re, c50_second_im;
    int imet_count, c50_count, imet_second_count, c50_second_count;
} sonde_centered_afsk_state;

/* Decimate complex IQ that is already centred on a signal into two slower
 * streams, one at the rate an iMet AFSK demodulator wants and one for the
 * SRS-C50. Each stream is the input averaged over `first` samples, and
 * those averages averaged over `second` (two boxcar stages, output rate =
 * input rate / (first * second)). It is a helper for a host that runs AFSK
 * demodulators of its own; the library's AFSK lanes (sonde_set_decoders)
 * do not need it, and it needs no context.
 *
 * state:  see sonde_centered_afsk_state; carried between calls.
 * config: the four factors.
 * iq, input_float_count, n_complex: the first n_complex interleaved pairs
 *     of a buffer of input_float_count floats are read. n_complex is at
 *     most input_float_count / 2 and at most INT_MAX / 2.
 * imet, c50 and their capacities: where the two outputs go, as interleaved
 *     pairs. The capacities count FLOATS, not pairs. A call writes, per
 *     output,
 *       2 * ((n_complex + count + second_count * first) / (first * second))
 *     floats (integer division before the multiplication by 2; count and
 *     second_count are that output's fill counts in the state), and the
 *     capacity must be at least that.
 *
 * Buffers that are not empty must not overlap each other or the two
 * structs; an empty one may be NULL. A call with n_complex == 0 leaves the
 * state as it is. The sums and divisions are plain float32 arithmetic in
 * input order, so a value that is not finite passes into the output as such
 * arithmetic gives it.
 *
 * Returns 0, or -1 for a NULL state or config, a factor or a fill count
 * outside its range, a count beyond the limits above, a needed buffer that
 * is NULL, or an output capacity that is too small; after -1 the state and
 * the outputs are untouched.
 *
 * Threading: the call is synchronous, keeps no pointer, allocates nothing
 * and calls nothing back. Calls on different states may run at the same
 * time; calls on one state must not. */
int sonde_centered_afsk_process(
    sonde_centered_afsk_state* state, const sonde_centered_afsk_config* config,
    const float* iq, size_t input_float_count, size_t n_complex,
    float* imet, size_t imet_float_capacity,
    float* c50, size_t c50_float_capacity);

/* Push real FM-demodulated audio (for replay/testing, e.g. 48 kHz mono), in
 * radians per sample as a quadrature discriminator gives it. sample_rate must
 * lie within SONDE_MIN_SAMPLE_RATE_HZ .. SONDE_MAX_SAMPLE_RATE_HZ (there is
 * no configured audio rate to fall back on): otherwise, for a null context
 * or buffer or count == 0, when memory runs out and for a context that has
 * failed ("When memory runs out" above), the call returns -1 and nothing is
 * processed. Sample values need not be finite or in any range. A sample that
 * is not a number counts as silence. The reference profile clips a sample
 * outside -32768 <= x < 32768 to the bound on its side, an infinity
 * included, so audio handed over at another scale (sample counts in place
 * of radians) decodes as long as its peaks stay below 32768, and with its
 * peaks clipped beyond that. In the embedded profile such a sample is
 * clipped or counts as silence, as each decoder does it; audio far above
 * the +/-pi of a discriminator is not decoded by its RS41 lane. */
int sonde_push_fm_audio(sonde_context ctx,
                        const float* samples,
                        size_t count,
                        double sample_rate);

/* ------------------------------------------------------------------ */
/* Control                                                             */
/* ------------------------------------------------------------------ */

/* Install a frequency scan plan. Returns 0 on success, -1 on invalid input:
 * a NULL ctx or plan, a mode that is not one of the sonde_scan_mode values,
 * or for BAND any of
 *  - start_hz or stop_hz not a number within 0 .. SONDE_MAX_FREQUENCY_HZ,
 *    or stop_hz <= start_hz;
 *  - step_hz not a number, <= 0 or above SONDE_MAX_FREQUENCY_HZ;
 *  - (stop_hz - start_hz) / step_hz above SONDE_MAX_SCAN_STEPS;
 *  - dwell_ms not a number, <= 0 or above SONDE_MAX_SCAN_DWELL_MS.
 * The four numbers of a MANUAL plan are not used and not checked. A refused
 * plan leaves the installed one in place. Also -1 in
 * the cases of "When memory runs out" above.
 * BAND sweeps are executed as digital retunes inside the
 * pushed IQ passband: steps farther than half the sample rate from the
 * pushed center frequency cannot be reached, so the host must retune the
 * hardware to cover wider bands. Dwell time is counted in signal samples
 * (deterministic for file replay). A CRC-valid frame holds the sweep at the
 * current step; sweeping resumes after several seconds without frames.
 * MANUAL keeps the frequency set via sonde_set_frequency / config. */
int sonde_set_scan_plan(sonde_context ctx, const sonde_scan_plan* plan);

/* Select the frequency to decode. When it differs from the pushed passband
 * center (see sonde_push_iq), the decoder digitally translates the target to
 * DC; offsets beyond half the sample rate are not reachable. Telemetry that
 * carries no measured frequency is stamped with this value. Returns 0, or
 * -1 for a NULL ctx or a frequency outside 0 .. SONDE_MAX_FREQUENCY_HZ. Also -1 in
 * the cases of "When memory runs out" above. */
int sonde_set_frequency(sonde_context ctx, double frequency_hz);

/* Set the channel-select filter TOTAL bandwidth (Hz) applied before the FM
 * discriminator. Narrower = higher SNR but only covers narrower sonde types;
 * it runs before type detection, so keep it >= the widest enabled type's
 * occupied bandwidth. Default 48 kHz (covers all types). Takes effect on the
 * next pushed block (rebuilds the FIR in place). The value is clamped to
 * 4 kHz .. 96 kHz. Returns 0, or -1 for a NULL ctx or NaN. Also -1 in
 * the cases of "When memory runs out" above. */
int sonde_set_channel_bandwidth(sonde_context ctx, double bandwidth_hz);

/* Copy up to `cap` targets into `out`, the one heard last first; returns the
 * number copied (0 for a NULL ctx or out). The library removes a target only
 * when a real serial replaces its provisional id
 * (SONDE_EVENT_TARGET_RENAMED), never for age: every other target heard
 * since the context was created is in the list, and which of them are stale
 * is for the host to decide (last_updated_utc_ms is the timestamp of the
 * target's latest telemetry, that is the sonde's clock, not the time of
 * reception). */
size_t sonde_get_active_targets(sonde_context ctx,
                                sonde_target_info* out, size_t cap);

/* ------------------------------------------------------------------ */
/* Parallel decode chains (multi-target scan)                          */
/* ------------------------------------------------------------------ */

/* Hard cap on simultaneous decode chains. Each chain pays the full
 * channelizer front-end cost at the input rate, so the count is bounded. */
#define SONDE_MAX_SCAN_CHAINS 6

/* Replace the active set of decode frequencies with `freqs_hz[0..n)`. Every
 * frequency gets its own independent decode chain (channelizer + demod +
 * decoders), all NCO-tuned within the SAME pushed IQ passband and fed from
 * every sonde_push_iq call. A frequency already being decoded keeps its
 * existing chain (filter/timing state and lock survive); new frequencies get
 * fresh chains; chains whose frequency was dropped are destroyed. A target
 * outside the pushed passband (|f - pushed cf| > sample_rate/2) is kept but
 * skipped — it consumes no CPU and simply never locks — and becomes live
 * again if a later push covers it. Telemetry from each chain is stamped with
 * that chain's frequency (unless the decoder measured its own).
 * n == 0 clears all chains (decodes nothing until the next call).
 * Returns 0 on success; -1 on NULL ctx, NULL freqs_hz with n > 0,
 * n > SONDE_MAX_SCAN_CHAINS, or a frequency outside
 * 0 .. SONDE_MAX_FREQUENCY_HZ. Also -1 in
 * the cases of "When memory runs out" above. */
int sonde_set_scan_targets(sonde_context ctx, const double* freqs_hz, size_t n);

/* Copy up to `cap` per-chain state snapshots into `out` (in the order the
 * targets were last set); returns the number copied. This is the signal the
 * policy layer drives the chain budget with: a chain that has ever_locked
 * and a small seconds_since_valid is decoding; one that never locked after
 * a generous dwell should be retargeted. */
size_t sonde_get_scan_chains(sonde_context ctx, sonde_scan_chain* out, size_t cap);

/* Block until the worker thread is through with everything that was pushed
 * before this call: it has processed it, or the overrun policy has shed it
 * (sonde_get_queue_overruns), and a retained input among it has been
 * released either way. Input that another thread pushes while this call
 * waits is not waited for. Returns at once for a context without a
 * worker thread. Do not call it from the event callback (the worker would
 * wait for itself), and not while holding a lock that a release callback
 * of sonde_push_iq_retained takes (the release it waits for may be running
 * on another thread). Returns 0, or -1 for a NULL ctx. Its use: after the
 * last push of a file or a capture, when the caller wants every frame of it
 * reported before it goes on (sonde_context_destroy drains the queue by
 * itself, and reports what it decodes while it does). */
int sonde_flush(sonde_context ctx);

/* Total worker-queue jobs shed by the overrun backpressure since the context
 * was created (monotonic; never resets). When the worker cannot keep up with
 * ingest, the queue sheds half its backlog as one contiguous gap — each shed
 * job is one dropped input block. A steadily increasing value means decode is
 * losing signal time to a CPU deficit ("decoder overloaded"), which is
 * otherwise indistinguishable from "no signal" at the telemetry level.
 * Returns 0 for a NULL ctx. */
uint64_t sonde_get_queue_overruns(sonde_context ctx);

/* Development-tap control: when nonzero, checksum-FAILING M10/M20 frames are
 * emitted through the event callback (crc_ok=0, type Unknown, raw bytes in
 * raw_frame_hex) for offline capture analysis. Default OFF; when OFF the
 * entire feature is inert (nothing is built, nothing is emitted).
 * Process-global (mirrors ONE app-global
 * dev setting, not per-context decode configuration); thread-safe (relaxed
 * atomic); may be called at any time, from any thread, with or without a live
 * sonde_context. Turning it off takes effect on the next failed decode — a
 * frame already being emitted completes normally. */
void sonde_set_failed_frame_capture(int enabled);

/* ------------------------------------------------------------------ */
/* Receiver controls                                                   */
/* ------------------------------------------------------------------ */

/* Since 0.2.0. Thread safety of the four calls of this section: each may be
 * made from any thread at any time, including while another thread pushes
 * samples. The value is stored atomically per chain and read by whichever
 * thread processes that chain's next block; with use_worker_thread that is
 * the worker, so blocks queued before the call are processed with the new
 * value. */

/* The bits of the `others` argument of sonde_set_decoders. */
#define SONDE_DECODERS_FSK   1
#define SONDE_DECODERS_AFSK  2
#define SONDE_DECODERS_HORUS 4
#define SONDE_DECODERS_RTTY  8

/* Choose the decoder families that run, independently of the create-time
 * config. A constrained receiver can run RS41 and the DFM-class lanes
 * without paying for everything else, or RS41 only. Honoured by both
 * numeric profiles.
 *
 * rs41:   nonzero runs the RS41 decoder.
 * others: a bit set of the SONDE_DECODERS_... values for every other type.
 *
 * Returns 0, or -1 for a NULL ctx, for a context that has failed and when
 * memory runs out ("When memory runs out" above). The choice applies to
 * every current chain at its next pushed block and to chains created later
 * (for them it overrides enable_rs41 / enable_all_decoders). Threading: see
 * the head of this section.
 *
 * The bits of `others`. Bit 0 (SONDE_DECODERS_FSK; its value is 1, so a
 * plain "true" selects exactly these) gates DFM and M10/M20. Bit 1
 * (SONDE_DECODERS_AFSK) gates the AFSK lanes: Intermet iMet-1-RS / iMet-4
 * (1200 baud) and Meteolabor SRS-C50 (2400 baud). The AFSK lanes have their
 * own bit, and enable_all_decoders does not turn them on, because a host
 * that still decodes these types itself would otherwise receive every frame
 * twice, and because a constrained receiver can afford them without the DFM
 * and M10/M20 lanes. Pass
 * SONDE_DECODERS_FSK | SONDE_DECODERS_AFSK for every radiosonde lane. iMet
 * identity needs the host's wall clock for the date (the frames carry only
 * the time of day): with a system clock before 2024 the frames are still
 * decoded, but stay SONDE_TYPE_IMET with an empty serial and
 * timestamp_utc_ms = 0.
 *
 * Bit 2 (SONDE_DECODERS_HORUS) gates the Horus Binary lane (100 baud 4FSK,
 * v1 / v2 / v3) and bit 3 (SONDE_DECODERS_RTTY) the openSTRATOkit RTTY lane
 * (300 baud, 610 Hz shift). Like the AFSK lanes they are off by default and
 * not part of enable_all_decoders, for the same two reasons: a host may
 * still decode these payloads itself, and each lane has a cost a
 * constrained receiver must be able to decline (the RTTY lane keeps one
 * second of channel IQ, about 200 kB in the embedded profile). Both listen
 * at the chain's own frequency on any band and find their tones anywhere in
 * roughly +-4 kHz (Horus) or +-10 kHz (RTTY) of it. They need channel IQ:
 * sonde_push_fm_audio does not feed them. Bits above 3 are reserved. */
int sonde_set_decoders(sonde_context ctx, int rs41, int others);

/* Horus Binary V1 / V2 payload-ID assignments for the Horus lane. Those
 * packets carry a number; the payload callsign SondeHub is keyed by comes
 * from the published ID list. `text` is that list: one "id,callsign" per
 * line, '#' comments and blank lines ignored, `length` bytes (no terminator
 * needed). The list is checked as a whole and refused (-1, the previous
 * table stays) when any line is malformed, an ID is outside 0..65535 or
 * repeated, a callsign is not 1..64 of [A-Za-z0-9-/_], it has more than 4096
 * entries or none, or it is longer than 262144 bytes. Returns the number of
 * assignments. text == NULL or length == 0 clears the table (returns 0).
 * Without a table only the one built-in assignment (58) resolves; every
 * other V1 / V2 payload is decoded with an empty payload_callsign and stays
 * local. Thread-safe; takes effect for the next decoded packet. libsonde
 * does no networking: fetching and verifying the list is the host's job. Also -1 in
 * the cases of "When memory runs out" above. */
int sonde_set_horus_payload_ids(sonde_context ctx, const char* text, size_t length);

/* Preferred demodulator (channel) sample rate in Hz. The embedded numeric
 * profile (the ESP32 builds, or a host build configured with
 * SONDE_NUMERIC_PROFILE=embedded) honours 48000 for channels up to 30 kHz
 * wide or 96000; 0 selects the profile default (48000 for channels up to
 * 30 kHz, 96000 for wider ones). The reference profile always runs its
 * ~96 kHz channel and ignores the hint. Other
 * positive values are not a supported configuration. Takes effect on the
 * next pushed block (the channel filters are rebuilt). Returns 0, or -1 for
 * a NULL ctx or a rate that is neither 0 nor within
 * SONDE_MIN_DEMOD_RATE_HZ .. SONDE_MAX_DEMOD_RATE_HZ. Also -1 in
 * the cases of "When memory runs out" above. */
int sonde_set_demod_rate(sonde_context ctx, double hz);

/* In-channel IQ DC notch ahead of the FM discriminator (default enabled).
 * It removes a receiver DC offset (an RTL-SDR centre spike) that lands on
 * the decode target when the hardware is tuned to the target. A host whose
 * hardware DC can never be at the target (it pushes a channel it has already
 * translated to DC from an offset tune, for example a front end that
 * delivers a pre-decimated channel) passes 0: the notch then has no receiver
 * DC to remove, and it would only subtract the signal's own carrier line,
 * which a GFSK sonde within ~1 Hz of the target concentrates at DC while it
 * sends a long alternating run. Honoured by the embedded numeric profile;
 * the reference profile always keeps the notch and ignores the call.
 * Applies to every current chain at its next pushed block and to chains
 * created later. Returns 0, or -1 for a NULL ctx. Also -1 in
 * the cases of "When memory runs out" above. */
int sonde_set_iq_dc_notch(sonde_context ctx, int enabled);

/* ------------------------------------------------------------------ */
/* Packet-radio input                                                 */
/* ------------------------------------------------------------------ */

/* Since 0.2.0. Hard symbol decisions that a packet radio (a
 * CC1101 or an SX126x in FSK packet mode) captured right after its OWN
 * sync-word match: one frame per call for RS41 and DFM. Nothing here runs a
 * demodulator; the symbols go straight to the type's frame decoder (RS41:
 * de-whitening, Reed-Solomon, packet CRCs and the identity trust gates;
 * DFM: Manchester, Hamming(8,4) and the cross-frame accumulator), so trust
 * gates, serial_confirmed and position_epoch_complete mean exactly what they
 * mean on the sample paths.
 *
 * The context's listen frequency (sonde_set_frequency) is the signal
 * identity, as for sonde_push_fm_audio: change it on every deliberate retune
 * (a change of 1 Hz or more resets the decoders' cross-frame state: RS41
 * calibration, the DFM serial accumulator) and keep it fixed while an AFC
 * trims the radio; report the trim in freq_error_hz. Telemetry carries
 * frequency_hz = the listen frequency, frequency_error_hz = freq_error_hz
 * (0 when NaN) and rssi_estimate = rssi_dbm (the radio's own measurement;
 * NaN when unknown). sonde_set_decoders gates the types as on the other
 * paths (rs41 / others). The sample paths never use this input. Processed
 * on the worker thread like the other
 * pushes (the symbols are copied), through the same bounded queue: a
 * backlog past its limit is shed (sonde_get_queue_overruns). */
typedef struct {
    uint32_t       struct_size;   /* sizeof(sonde_radio_symbols); fields are appended only */
    /* Which frame decoder the symbols go to: SONDE_TYPE_RS41, or any of the
     * four DFM values (SONDE_TYPE_DFM, _DFM06, _DFM09, _DFM17), which all
     * mean the one DFM decoder. This is an input only: the type the
     * telemetry then carries is decided by the frames, and is never
     * SONDE_TYPE_DFM09. */
    sonde_type     type;
    /* nbits symbols in transmission order, packed MSB first (symbol i is
     * (data[i / 8] >> (7 - i % 8)) & 1, the order a radio FIFO delivers),
     * starting with the first symbol AFTER the type's registry header:
     *   RS41: frame bit 64 (frame byte 8, bits LSB first on air); at least
     *         312 * 8 bits (a standard 320-byte frame), 510 * 8 for an
     *         extended one;
     *   DFM:  chip 32 of the 560-chip frame (Manchester chips, not data
     *         bits); at least 528 chips. */
    const uint8_t* data;
    size_t         nbits;
    int            inverted;      /* nonzero: complement every symbol (the other FSK sense) */
    double         freq_error_hz; /* carrier - listen frequency, Hz; NaN = unknown */
    double         rssi_dbm;      /* radio RSSI at the sync, dBm; NaN = unknown */
    /* Monotonic time of the first symbol after the header, microseconds
     * (any epoch, constant per context). DFM: the frame-slot clock of the
     * cross-frame gates, slot = llround(time_us / 224000.0); give frame k of
     * one continuous capture time_us + k * 224000. Unused for RS41. */
    int64_t        time_us;
} sonde_radio_symbols;

/* Returns 0 when the frame was handed to the decoder (telemetry, if any,
 * arrives through the event callback), -1 for a NULL context or input, a
 * struct_size below this layout, NULL data, too few bits, or a type without
 * a packet-radio path (M10/M20 and the others today). Also -1 in
 * the cases of "When memory runs out" above. */
int sonde_push_radio_symbols(sonde_context ctx, const sonde_radio_symbols* in);

#ifdef __cplusplus
} /* extern "C" */
#endif

#endif /* SONDE_H */
