// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 Clive Blackledge
//
// The smallest program that links libsonde on ESP-IDF: create a context for
// int16 IQ, push one block of silence, report, destroy. A real receiver
// replaces the block of silence by samples from its radio and keeps the
// context. Under ESP-IDF the library is built in its embedded numeric
// profile.

#include <sonde.h>

#include <stdio.h>

static void on_event(const sonde_event* e, void* user) {
    (void)user;
    if (e->type == SONDE_EVENT_TELEMETRY && e->telemetry)
        printf("telemetry: frame %u\n", (unsigned)e->telemetry->frame_counter);
}

void app_main(void) {
    printf("libsonde API %d.%d.%d\n", SONDE_API_VERSION_MAJOR,
           SONDE_API_VERSION_MINOR, SONDE_API_VERSION_PATCH);

    sonde_config cfg;
    sonde_config_defaults(&cfg);
    cfg.use_worker_thread = 0;              /* decode on the calling task */
    cfg.sample_format = SONDE_SAMPLE_INT16_IQ;
    cfg.input_sample_rate = 250000.0;
    sonde_context ctx = sonde_context_create(&cfg);
    if (!ctx) {
        printf("no context\n");
        return;
    }
    sonde_set_event_callback(ctx, on_event, NULL);

    static int16_t iq[2 * 1024];            /* silence */
    const int rc = sonde_push_iq(ctx, iq, 1024, 0.0, 0.0);
    printf("push returned %d\n", rc);
    sonde_context_destroy(ctx);
}
