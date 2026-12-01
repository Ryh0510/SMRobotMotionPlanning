#pragma once
#include <cstddef>
#include <stdexcept>
#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#endif
namespace rws_native_planning::detail {
// Includes the existing system/process allocation: this is an 80% total-RAM
// ceiling, not permission to allocate another 80% of already available RAM.
inline std::size_t nativeBatchHostBudgetBytes() {
#ifdef _WIN32
    MEMORYSTATUSEX host{};host.dwLength=sizeof(host);
    if(!GlobalMemoryStatusEx(&host))throw std::runtime_error("Native batch memory query failed");
    const auto ceiling=host.ullTotalPhys/5u*4u;
    const auto used=host.ullTotalPhys-host.ullAvailPhys;
    if(used>=ceiling)throw std::runtime_error("Native batch memory unavailable below 80% physical-memory ceiling");
    return static_cast<std::size_t>(ceiling-used);
#else
    throw std::runtime_error("Native batch memory accounting unavailable on this platform");
#endif
}
// Conservative peak estimate for coexisting flat uploads, goals, vector roots,
// ownership arrays, native FK tasks and geometric records, per CUDA seed row.
inline constexpr std::size_t nativeBatchHostBytesPerSeed=1024;
}
