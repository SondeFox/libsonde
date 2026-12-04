// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 Clive Blackledge
#include "target_store.h"

#include <algorithm>
#include <cstdio>

namespace sonde {

std::string TargetStore::provisionalKey(const Telemetry& t) {
    if (t.type == Type::Unknown || !(t.frequency_hz > 0.0)) return {};
    char buf[48];
    std::snprintf(buf, sizeof(buf), "%s-%.0fkHz", typeShortName(t.type),
                  t.frequency_hz / 1000.0);
    return buf;
}

bool TargetStore::update(const Telemetry& t, std::string* retired_key) {
    // Store keys are real sonde serials whenever one is known. Some decoders
    // (DFM) need several frames before the serial is assembled; keying such
    // telemetry by "" would collapse every anonymous sonde into one
    // flickering entry. Instead, telemetry that already carries a concrete
    // type and frequency gets a provisional type+frequency key so the target
    // surfaces immediately: distinct frequencies stay distinct, and once the
    // real serial arrives that entry is ADOPTED (below). Fully anonymous
    // telemetry is still rejected.
    if (retired_key) retired_key->clear();
    std::string key = t.serial;
    if (key.empty()) {
        key = provisionalKey(t);
        if (key.empty()) return false;
    } else {
        // Identity revealed. This sonde has been surfacing under the
        // provisional key its OWN type+frequency mints, so recompute that key
        // and retire the entry as part of adopting the real serial. Leaving it
        // to age out is what showed the operator two entries for one balloon
        // and stranded the launch segment of the track under a dead id.
        //
        // Only those exact keys are touched: a provisional of another type,
        // or on another frequency, is a DIFFERENT sonde and must survive.
        // The prov != key guard keeps a (pathological) serial that looks
        // like a provisional id from erasing its own freshly-keyed entry.
        //
        // Two keys are candidates, not one: the frame that completes a DFM
        // serial assembly can determine the SUBTYPE in the same instant (the
        // 0xA assembly both names the unit and identifies DFM17), so the
        // pre-serial frames surfaced under the GENERIC family key
        // ("DFM-405800kHz") while this frame's own type now mints
        // "DFM17-405800kHz". Retire whichever exists — leaving the generic
        // one to age out is exactly the two-entries/dead-launch-segment bug
        // this path was built to prevent.
        std::string provs[2] = {provisionalKey(t), {}};
        if (t.type == Type::DFM06 || t.type == Type::DFM09 ||
            t.type == Type::DFM17) {
            Telemetry generic = t;
            generic.type = Type::DFM;
            provs[1] = provisionalKey(generic);
        } else if (t.type == Type::iMet1 || t.type == Type::iMet4) {
            // Same shape for iMet: the frames before the identity consensus
            // surfaced under the generic "iMet-<kHz>kHz" key, and the frame
            // that confirms the serial also decides the model.
            Telemetry generic = t;
            generic.type = Type::iMet;
            provs[1] = provisionalKey(generic);
        } else if ((t.type == Type::HorusV1 || t.type == Type::HorusV2) &&
                   !t.payload_callsign.empty() && t.payload_id >= 0) {
            // A Horus V1 / V2 payload surfaced under its numeric placeholder
            // until the payload-ID table named it (HorusLane removes the
            // same "HORUSV1-<id>" target).
            provs[1] = std::string(t.type == Type::HorusV1 ? "HORUSV1-" : "HORUSV2-") +
                       std::to_string(t.payload_id);
        }
        for (const std::string& prov : provs) {
            if (!prov.empty() && prov != key && entries_.erase(prov) > 0) {
                // Erased an entry -> this frame is the adoption. Later
                // frames of the same flight recompute the same keys, find
                // nothing, and report nothing: the rename fires once, not
                // forever.
                if (retired_key && retired_key->empty()) *retired_key = prov;
            }
        }
    }
    bool is_new = entries_.find(key) == entries_.end();
    Entry& e = entries_[key];
    e.telemetry = t;
    if (e.telemetry.serial.empty()) {
        // Surface the provisional id to consumers that display the serial.
        e.telemetry.serial = key;
    }
    e.last_seen = Clock::now();
    return is_new;
}

std::vector<std::string> TargetStore::ageOut(Clock::duration timeout) {
    std::vector<std::string> lost;
    auto now = Clock::now();
    for (auto it = entries_.begin(); it != entries_.end();) {
        if (now - it->second.last_seen > timeout) {
            lost.push_back(it->first);
            it = entries_.erase(it);
        } else {
            ++it;
        }
    }
    return lost;
}

std::vector<Telemetry> TargetStore::snapshot() const {
    std::vector<Telemetry> out;
    out.reserve(entries_.size());
    std::vector<std::pair<Clock::time_point, const Telemetry*>> ordered;
    ordered.reserve(entries_.size());
    for (const auto& kv : entries_) ordered.emplace_back(kv.second.last_seen, &kv.second.telemetry);
    std::sort(ordered.begin(), ordered.end(),
              [](const auto& a, const auto& b) { return a.first > b.first; });
    for (const auto& p : ordered) out.push_back(*p.second);
    return out;
}

const Telemetry* TargetStore::find(const std::string& serial) const {
    auto it = entries_.find(serial);
    return it == entries_.end() ? nullptr : &it->second.telemetry;
}

} // namespace sonde
