// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 Clive Blackledge
//
// decode: the C API from C++. A context held by a smart pointer, the event
// callback bridged to a member function, and telemetry copied out of the
// callback into a container.
//
//   decode FILE SAMPLE_RATE_HZ        (interleaved int16 IQ)
//   decode testdata/dfm_real_iq250k_i16.bin 250000

#include <sonde.h>

#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <memory>
#include <vector>

namespace {

struct Destroy {
    void operator()(sonde_context_s* c) const { sonde_context_destroy(c); }
};
using Context = std::unique_ptr<sonde_context_s, Destroy>;

class Receiver {
public:
    explicit Receiver(double rate) {
        sonde_config cfg;
        sonde_config_defaults(&cfg);
        cfg.use_worker_thread = 0;      // callbacks run inside push()
        cfg.enable_all_decoders = 1;
        cfg.sample_format = SONDE_SAMPLE_INT16_IQ;
        cfg.input_sample_rate = rate;
        ctx_.reset(sonde_context_create(&cfg));
        if (ctx_) sonde_set_event_callback(ctx_.get(), &Receiver::trampoline, this);
    }
    bool ok() const { return static_cast<bool>(ctx_); }
    bool push(const std::vector<int16_t>& iq) {
        return sonde_push_iq(ctx_.get(), iq.data(), iq.size() / 2, 0.0, 0.0) == 0;
    }
    void finish() { sonde_flush(ctx_.get()); }
    const std::vector<sonde_telemetry>& records() const { return records_; }

private:
    static void trampoline(const sonde_event* e, void* self) {
        static_cast<Receiver*>(self)->on_event(*e);
    }
    void on_event(const sonde_event& e) {
        // The event points at the library's storage: keep a copy, not the pointer.
        if (e.type == SONDE_EVENT_TELEMETRY && e.telemetry) records_.push_back(*e.telemetry);
    }
    Context ctx_;
    std::vector<sonde_telemetry> records_;
};

}  // namespace

int main(int argc, char** argv) {
    if (argc != 3) {
        std::fprintf(stderr, "usage: %s FILE SAMPLE_RATE_HZ\n", argv[0]);
        return 2;
    }
    Receiver rx(std::atof(argv[2]));
    if (!rx.ok()) {
        std::fprintf(stderr, "sample rate %s is outside what libsonde takes\n", argv[2]);
        return 2;
    }
    std::ifstream in(argv[1], std::ios::binary);
    if (!in) {
        std::fprintf(stderr, "cannot open %s\n", argv[1]);
        return 1;
    }
    std::vector<int16_t> iq(2 * 4096);
    while (in.read(reinterpret_cast<char*>(iq.data()),
                   static_cast<std::streamsize>(iq.size() * sizeof(int16_t))) || in.gcount() > 0) {
        iq.resize(static_cast<size_t>(in.gcount()) / (2 * sizeof(int16_t)) * 2);
        if (iq.empty() || !rx.push(iq)) break;
        iq.resize(2 * 4096);
    }
    rx.finish();

    const auto& r = rx.records();
    std::printf("%zu telemetry records\n", r.size());
    if (!r.empty())
        std::printf("last: frame %u, altitude %.1f m, %d satellites\n",
                    static_cast<unsigned>(r.back().frame_counter), r.back().altitude_meters,
                    r.back().sats);
    return r.empty() ? 1 : 0;
}
