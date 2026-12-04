// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 Clive Blackledge
//
// Target store: the most recent telemetry per sonde serial. It can age
// entries out (ageOut below), but nothing in the library calls that today:
// entries stay until the context is destroyed, and SONDE_EVENT_LOST_TARGET
// is never sent.

#ifndef SONDE_TARGET_STORE_H
#define SONDE_TARGET_STORE_H

#include "types.h"

#include <chrono>
#include <string>
#include <unordered_map>
#include <vector>

namespace sonde {

class TargetStore {
public:
    using Clock = std::chrono::steady_clock;

    struct Entry {
        Telemetry   telemetry;
        Clock::time_point last_seen;
    };

    // The provisional key that serial-less telemetry of this type+frequency is
    // stored under ("DFM-405800kHz"); "" when the telemetry is too anonymous
    // to key at all (unknown type or no frequency).
    //
    // ONE helper serves both directions -- minting the key for serial-less
    // telemetry, and recomputing it when the real serial arrives to find the
    // entry to retire -- so the two constructions cannot drift apart. A typo
    // in a second copy would silently reinstate the duplicate-target bug.
    static std::string provisionalKey(const Telemetry& t);

    // Update or insert telemetry; returns true if this key is new.
    //
    // When `t` carries a real serial that ADOPTS an existing provisional entry
    // for the same sonde, the provisional is retired here (exactly one entry
    // survives) and its key is written to `retired_key` so the caller can emit
    // SONDE_EVENT_TARGET_RENAMED. `retired_key` is cleared otherwise, and only
    // the first adoption reports -- later frames find nothing to retire.
    bool update(const Telemetry& t, std::string* retired_key = nullptr);

    // Remove the entries not updated for longer than `timeout` and return
    // their serials. It sends no event itself, and the library has no caller
    // for it (see the head of this file).
    std::vector<std::string> ageOut(Clock::duration timeout);

    // Snapshot of active targets, newest-first.
    std::vector<Telemetry> snapshot() const;

    bool empty() const { return entries_.empty(); }
    size_t size() const { return entries_.size(); }

    // Look up the latest telemetry for a serial (nullptr if absent).
    const Telemetry* find(const std::string& serial) const;

private:
    std::unordered_map<std::string, Entry> entries_;
};

} // namespace sonde

#endif // SONDE_TARGET_STORE_H
