#pragma once
#include <chrono>
#include <cstdio>
#include <cstdlib>

// MANNEQUIN_TIMING=1 prints how long each startup step took, to stderr.
namespace mannequin {
inline void startup_mark(const char* what) {
    static const bool on = std::getenv("MANNEQUIN_TIMING") != nullptr;
    static const auto t0 = std::chrono::steady_clock::now();
    static auto last = t0;
    if (!on) return;
    const auto now = std::chrono::steady_clock::now();
    auto ms = [](auto d) { return std::chrono::duration<double, std::milli>(d).count(); };
    std::fprintf(stderr, "[timing] %8.1f ms  (+%7.1f)  %s\n", ms(now - t0), ms(now - last), what);
    last = now;
}
}  // namespace mannequin
