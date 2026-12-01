#pragma once
#include <algorithm>
#include "NativeBatchMemoryBudget.h"
#include <cstddef>
#include <limits>
#include <stdexcept>
#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#endif

namespace rws_native_planning::detail {
// Capacity policy only: no IK mathematics, seeds or convergence criteria.
inline std::size_t cudaResourceSeedCapacity(std::size_t diagnosticBytes) {
#ifdef _WIN32
    static const std::size_t capacity = [diagnosticBytes]() {
        const auto module=LoadLibraryExW(L"nvcuda.dll",nullptr,LOAD_LIBRARY_SEARCH_SYSTEM32);
        if(!module)throw std::runtime_error("CUDA capacity query: driver unavailable");
        struct Library {HMODULE h;~Library(){FreeLibrary(h);}} library{module};
        using Init=int(__stdcall*)(unsigned);using Device=int(__stdcall*)(int*,int);
        using Retain=int(__stdcall*)(void**,int);using Release=int(__stdcall*)(int);
        using Get=int(__stdcall*)(void**);using Set=int(__stdcall*)(void*);
        using Memory=int(__stdcall*)(std::size_t*,std::size_t*);
        const auto init=reinterpret_cast<Init>(GetProcAddress(module,"cuInit"));
        const auto device=reinterpret_cast<Device>(GetProcAddress(module,"cuDeviceGet"));
        const auto retain=reinterpret_cast<Retain>(GetProcAddress(module,"cuDevicePrimaryCtxRetain"));
        const auto release=reinterpret_cast<Release>(GetProcAddress(module,"cuDevicePrimaryCtxRelease_v2"));
        const auto get=reinterpret_cast<Get>(GetProcAddress(module,"cuCtxGetCurrent"));
        const auto set=reinterpret_cast<Set>(GetProcAddress(module,"cuCtxSetCurrent"));
        const auto memory=reinterpret_cast<Memory>(GetProcAddress(module,"cuMemGetInfo_v2"));
        if(!init||!device||!retain||!release||!get||!set||!memory)
            throw std::runtime_error("CUDA capacity query: missing driver entry point");
        int ordinal=0;void* previous=nullptr;void* context=nullptr;
        if(init(0)||device(&ordinal,0)||get(&previous)||retain(&context,ordinal))
            throw std::runtime_error("CUDA capacity query: context unavailable");
        struct Context {Set set;Release release;void* previous;int ordinal;
            ~Context(){set(previous);release(ordinal);}} restore{set,release,previous,ordinal};
        std::size_t free=0,total=0;
        if(set(context)||memory(&free,&total))throw std::runtime_error("CUDA capacity query failed");
        constexpr std::size_t MiB=1024u*1024u;
        // Reserve driver/display headroom. Include the actual diagnostic buffer.
        const auto reserve=std::max(256u*MiB,total/20u);
        if(free<=reserve)throw std::runtime_error("CUDA capacity query: insufficient free device memory");
        const auto deviceRows=(free-reserve)/(16u*8u+6u*8u+6u*8u+4u+diagnosticBytes);
        const auto hostRows=nativeBatchHostBudgetBytes()/nativeBatchHostBytesPerSeed;
        // The unchanged kernel uses int for idx*16 and count+63.
        const auto indexRows=static_cast<std::size_t>(std::numeric_limits<int>::max()/16);
        const auto rows=std::min({deviceRows,hostRows,indexRows});
        if(!rows)throw std::runtime_error("CUDA capacity query: no supported seed rows");
        return rows;
    }();
    return capacity;
#else
    throw std::runtime_error("CUDA capacity unavailable on this platform");
#endif
}
}
