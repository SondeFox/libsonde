// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 Clive Blackledge
//
// Tiny assertion helpers — no external test framework dependency. Each test is
// a free function returning bool; main() runs them and reports.

#ifndef SONDE_TEST_HARNESS_H
#define SONDE_TEST_HARNESS_H

#include <cstdio>
#include <string>
#include <vector>

#define SONDE_CHECK(cond) \
    do { if (!(cond)) { ::sonde::test::fail(__FILE__, __LINE__, #cond); return false; } } while (0)

#define SONDE_CHECK_NEAR(a, b, tol) \
    do { double _a = (a), _b = (b), _t = (tol); \
         if (!(_a <= _b + _t && _a >= _b - _t)) { \
             ::sonde::test::fail(__FILE__, __LINE__, #a " ~= " #b); std::fprintf(stderr, "  got %.9g vs %.9g (tol %.3g)\n", _a, _b, _t); \
             return false; } } while (0)

namespace sonde::test {

inline std::vector<std::pair<std::string, bool (*)()>>& registry() {
    static std::vector<std::pair<std::string, bool (*)()>> r;
    return r;
}

inline void fail(const char* file, int line, const char* expr) {
    std::fprintf(stderr, "  FAIL %s:%d: %s\n", file, line, expr);
}

struct Registrar {
    Registrar(const char* name, bool (*fn)()) { registry().emplace_back(name, fn); }
};

#define SONDE_TEST(name) \
    static bool name(); \
    static ::sonde::test::Registrar reg_##name(#name, &name); \
    static bool name()

inline int runAll() {
    int failed = 0;
    for (auto& [n, fn] : registry()) {
        std::printf("[ RUN      ] %s\n", n.c_str());
        bool ok = fn();
        std::printf("[ %s ] %s\n", ok ? "  OK  " : "FAILED", n.c_str());
        if (!ok) ++failed;
    }
    std::printf("\n%d/%zu passed\n",
                static_cast<int>(registry().size() - failed), registry().size());
    return failed ? 1 : 0;
}

} // namespace sonde::test

#endif // SONDE_TEST_HARNESS_H
