// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 Clive Blackledge
//
// scan_targets: decode several frequencies of one IQ passband at once and
// say which of them carried a sonde. Each frequency gets its own decode
// chain; all are fed by the same sonde_push_iq calls.
//
//   scan_targets FILE SAMPLE_RATE_HZ CENTER_HZ FREQ_HZ [FREQ_HZ ...]
//   scan_targets testdata/dfm_real_iq250k_i16.bin 250000 405800000
//                405750000 405801190 405860000      (one command line)

#include <sonde.h>

#include <stdio.h>
#include <stdlib.h>

int main(int argc, char** argv) {
    if (argc < 5 || argc - 4 > SONDE_MAX_SCAN_CHAINS) {
        fprintf(stderr, "usage: %s FILE SAMPLE_RATE_HZ CENTER_HZ FREQ_HZ ... (at most %d)\n",
                argv[0], SONDE_MAX_SCAN_CHAINS);
        return 2;
    }
    const double rate = atof(argv[2]);
    const double center = atof(argv[3]);
    double freqs[SONDE_MAX_SCAN_CHAINS];
    const size_t n_freqs = (size_t)(argc - 4);
    for (size_t i = 0; i < n_freqs; i++) freqs[i] = atof(argv[4 + i]);

    sonde_config cfg;
    sonde_config_defaults(&cfg);
    cfg.use_worker_thread = 0;
    cfg.enable_all_decoders = 1;
    cfg.sample_format = SONDE_SAMPLE_INT16_IQ;
    cfg.input_sample_rate = rate;
    sonde_context ctx = sonde_context_create(&cfg);
    if (!ctx) return 2;
    /* A target farther than half the sample rate from the pushed centre is
     * kept but never locks; a frequency outside the range is refused. */
    if (sonde_set_scan_targets(ctx, freqs, n_freqs) != 0) {
        fprintf(stderr, "a frequency was refused\n");
        sonde_context_destroy(ctx);
        return 2;
    }

    FILE* f = fopen(argv[1], "rb");
    if (!f) {
        perror(argv[1]);
        sonde_context_destroy(ctx);
        return 1;
    }
    static int16_t iq[2 * 4096];
    size_t n;
    while ((n = fread(iq, 2 * sizeof iq[0], 4096, f)) > 0)
        sonde_push_iq(ctx, iq, n, rate, center);   /* the centre the receiver was tuned to */
    fclose(f);
    sonde_flush(ctx);

    sonde_scan_chain chains[SONDE_MAX_SCAN_CHAINS];
    const size_t got = sonde_get_scan_chains(ctx, chains, SONDE_MAX_SCAN_CHAINS);
    int locked = 0;
    for (size_t i = 0; i < got; i++) {
        printf("%.0f Hz: %s, %llu frames\n", chains[i].frequency_hz,
               chains[i].ever_locked ? "sonde" : "nothing",
               (unsigned long long)chains[i].frames_decoded);
        locked += chains[i].ever_locked;
    }
    sonde_context_destroy(ctx);
    return locked > 0 ? 0 : 1;
}
