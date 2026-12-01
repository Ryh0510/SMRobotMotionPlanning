#pragma once
#include <algorithm>
#include <cstdint>
#include <thread>
#include <omp.h>
#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#endif

namespace rws_native_planning::detail {
// Thread count budget, not a CPU utilization throttle. Explicit smaller counts
// (including ordered single-worker algorithms) remain smaller.
inline int collisionWorkerBudget(unsigned available, int requested = 0) {
    const auto budget = static_cast<int>(std::max<std::uint64_t>(1,
        static_cast<std::uint64_t>(available) * 4 / 5));
    return requested <= 0 ? budget : std::clamp(requested, 1, budget);
}

inline unsigned availableCollisionProcessors() {
    const auto hardware = std::thread::hardware_concurrency();
    auto available = static_cast<unsigned>(std::max(1, omp_get_num_procs()));
    if (hardware) available = std::min(available, hardware);
#ifdef _WIN32
    DWORD_PTR processMask = 0, systemMask = 0;
    if (GetProcessAffinityMask(GetCurrentProcess(), &processMask, &systemMask) && processMask) {
        unsigned count = 0;
        for (; processMask; processMask &= processMask - 1) ++count;
        available = std::min(available, count);
    }
#endif
    return std::max(1u, available);
}

inline int collisionWorkerCount(int requested = 0) {
    return collisionWorkerBudget(availableCollisionProcessors(), requested);
}
}
