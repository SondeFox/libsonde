// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 Clive Blackledge
//
// decode_iq: decode a file of interleaved int16 IQ samples and print one line
// per telemetry record. The receiver is taken to have been tuned to the sonde.
//
//   decode_iq FILE SAMPLE_RATE_HZ
//   decode_iq testdata/dfm_real_iq250k_i16.bin 250000

#include <sonde.h>

#include <stdio.h>
#include <stdlib.h>

static int records;

/* Runs on the thread that decodes: here, inside sonde_push_iq. */
static void on_event(const sonde_event* e, void* user) {
    (void)user;
    if (e->type != SONDE_EVENT_TELEMETRY || !e->telemetry) return;
    const sonde_telemetry* t = e->telemetry;    /* copy what you keep */
    printf("serial=%s frame=%u altitude=%.1f m satellites=%d\n",
           t->serial[0] ? t->serial : "(not yet known)",
           (unsigned)t->frame_counter, t->altitude_meters, t->sats);
    records++;
}

int main(int argc, char** argv) {
    if (argc != 3) {
        fprintf(stderr, "usage: %s FILE SAMPLE_RATE_HZ\n", argv[0]);
        return 2;
    }
    const double rate = atof(argv[2]);

    sonde_config cfg;
    sonde_config_defaults(&cfg);        /* RS41 only, worker thread on */
    cfg.use_worker_thread = 0;          /* decode inside sonde_push_iq */
    cfg.enable_all_decoders = 1;        /* add DFM and M10 / M20 */
    cfg.sample_format = SONDE_SAMPLE_INT16_IQ;
    cfg.input_sample_rate = rate;
    sonde_context ctx = sonde_context_create(&cfg);
    if (!ctx) {                         /* a configuration it refuses */
        fprintf(stderr, "sample rate %s is outside what libsonde takes\n", argv[2]);
        return 2;
    }
    sonde_set_event_callback(ctx, on_event, NULL);

    FILE* f = fopen(argv[1], "rb");
    if (!f) {
        perror(argv[1]);
        sonde_context_destroy(ctx);
        return 1;
    }
    static int16_t iq[2 * 4096];        /* interleaved I, Q */
    size_t n;
    while ((n = fread(iq, 2 * sizeof iq[0], 4096, f)) > 0) {
        /* n complex samples. Rate 0: the configured one. Centre 0: the
         * buffer is centred on the frequency being decoded. */
        if (sonde_push_iq(ctx, iq, n, 0.0, 0.0) != 0) {
            fprintf(stderr, "push refused\n");
            break;
        }
    }
    fclose(f);
    sonde_flush(ctx);
    sonde_context_destroy(ctx);
    return records > 0 ? 0 : 1;
}
