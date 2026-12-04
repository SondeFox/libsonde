// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 Clive Blackledge
//
// decode_fm_audio: decode FM-discriminator audio, stored as mono int16, and
// print one line per telemetry record. libsonde takes the audio in radians
// per sample; COUNTS_PER_RADIAN says how the file scales it.
//
//   decode_fm_audio FILE SAMPLE_RATE_HZ [COUNTS_PER_RADIAN]
//   decode_fm_audio testdata/rs41_real_fm96k_i16.bin 96000 10000

#include <sonde.h>

#include <math.h>
#include <stdio.h>
#include <stdlib.h>

static int records;

static void on_event(const sonde_event* e, void* user) {
    (void)user;
    if (e->type != SONDE_EVENT_TELEMETRY || !e->telemetry) return;
    const sonde_telemetry* t = e->telemetry;
    printf("%s serial %s, frame=%u altitude=%.1f m",
           t->type == SONDE_TYPE_RS41 ? "RS41" : "other",
           t->serial_confirmed ? "confirmed" : "not confirmed",
           (unsigned)t->frame_counter, t->altitude_meters);
    /* NaN means "not decoded": test before use. */
    if (isfinite(t->temperature_c)) printf(" temperature=%.1f C", t->temperature_c);
    printf("\n");
    records++;
}

int main(int argc, char** argv) {
    if (argc != 3 && argc != 4) {
        fprintf(stderr, "usage: %s FILE SAMPLE_RATE_HZ [COUNTS_PER_RADIAN]\n", argv[0]);
        return 2;
    }
    const double rate = atof(argv[2]);
    const float scale = argc == 4 ? (float)atof(argv[3]) : 10000.0f;
    if (!(scale > 0.0f)) {
        fprintf(stderr, "COUNTS_PER_RADIAN must be above 0\n");
        return 2;
    }

    sonde_config cfg;
    sonde_config_defaults(&cfg);
    cfg.use_worker_thread = 0;
    cfg.enable_all_decoders = 1;
    sonde_context ctx = sonde_context_create(&cfg);
    if (!ctx) return 1;
    sonde_set_event_callback(ctx, on_event, NULL);

    FILE* f = fopen(argv[1], "rb");
    if (!f) {
        perror(argv[1]);
        sonde_context_destroy(ctx);
        return 1;
    }
    static int16_t pcm[8192];
    static float audio[8192];
    size_t n;
    while ((n = fread(pcm, sizeof pcm[0], 8192, f)) > 0) {
        for (size_t i = 0; i < n; i++) audio[i] = (float)pcm[i] / scale;
        /* There is no configured audio rate: every push names it. */
        if (sonde_push_fm_audio(ctx, audio, n, rate) != 0) {
            fprintf(stderr, "sample rate %s is outside what libsonde takes\n", argv[2]);
            break;
        }
    }
    fclose(f);
    sonde_flush(ctx);
    sonde_context_destroy(ctx);
    return records > 0 ? 0 : 1;
}
