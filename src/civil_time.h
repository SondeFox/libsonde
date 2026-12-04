// SPDX-License-Identifier: Apache-2.0
//
// Copyright (c) 2026 Clive Blackledge
//
// Not derived from any GPL-licensed source. See LICENSE and PROVENANCE.md.
//
// Civil-date arithmetic shared by decoders that assemble a Unix timestamp
// from a sonde's broadcast UTC calendar date (M10 variants, DFM).

#ifndef SONDE_CIVIL_TIME_H
#define SONDE_CIVIL_TIME_H

#include <cstdint>

namespace sonde {

// Days since the Unix epoch for a proleptic-Gregorian civil date. This and
// civilFromDays follow Howard Hinnant's public-domain date algorithms
// (era/day-of-era arithmetic; valid far beyond any sonde's lifetime).
inline int64_t daysFromCivil(int y, int m, int d) {
    y -= (m <= 2);
    const int64_t era = (y >= 0 ? y : y - 399) / 400;
    const unsigned yoe = unsigned(y - era * 400);                       // [0,399]
    const unsigned doy = (153u * unsigned(m + (m > 2 ? -3 : 9)) + 2u) / 5u +
                         unsigned(d) - 1u;                              // [0,365]
    const unsigned doe = yoe * 365u + yoe / 4u - yoe / 100u + doy;      // [0,146096]
    return era * 146097 + int64_t(doe) - 719468;
}

// Inverse of daysFromCivil: civil date of a day count since the Unix epoch
// (the same era/day-of-era arithmetic, run backwards).
inline void civilFromDays(int64_t days, int& y, int& m, int& d) {
    const int64_t z = days + 719468;
    const int64_t era = (z >= 0 ? z : z - 146096) / 146097;
    const unsigned doe = unsigned(z - era * 146097);                    // [0,146096]
    const unsigned yoe = (doe - doe / 1460u + doe / 36524u - doe / 146096u) / 365u;
    const unsigned doy = doe - (365u * yoe + yoe / 4u - yoe / 100u);    // [0,365]
    const unsigned mp = (5u * doy + 2u) / 153u;                         // [0,11]
    d = int(doy - (153u * mp + 2u) / 5u + 1u);
    m = int(mp < 10u ? mp + 3u : mp - 9u);
    y = int(int64_t(yoe) + era * 400 + (m <= 2 ? 1 : 0));
}

} // namespace sonde

#endif // SONDE_CIVIL_TIME_H
