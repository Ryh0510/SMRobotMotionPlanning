#pragma once
#include <chrono>
#include <filesystem>
#include <functional>
#include <stdexcept>
#include <string>
#include <system_error>
#include <thread>
#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#endif

namespace rws_native_planning::detail {
// Readers may briefly hold a Windows handle without FILE_SHARE_DELETE. Keep
// the previous archive intact and retry replacement, never delete it first.
inline unsigned commitPlanningArchive(const std::filesystem::path& pending,
    const std::filesystem::path& target, const std::function<bool()>& cancelled = {},
    std::chrono::milliseconds maximumWait = std::chrono::seconds(5))
{
    const auto deadline=std::chrono::steady_clock::now()+maximumWait;
    unsigned attempts=0;
    for(;;) {
        if(cancelled && cancelled())
            throw std::runtime_error("Archive commit cancelled; pending file retained: "+pending.u8string());
        ++attempts;
#ifdef _WIN32
        if(MoveFileExW(pending.c_str(),target.c_str(),MOVEFILE_REPLACE_EXISTING|MOVEFILE_WRITE_THROUGH))return attempts;
        const auto error=GetLastError();
        const bool transient=error==ERROR_SHARING_VIOLATION || error==ERROR_LOCK_VIOLATION || error==ERROR_ACCESS_DENIED;
        if(transient && std::chrono::steady_clock::now()<deadline) {
            std::this_thread::sleep_for(std::chrono::milliseconds(50));
            continue;
        }
        throw std::runtime_error("Cannot commit planning archive '"+target.u8string()+
            "' from '"+pending.u8string()+"'; Win32 error "+std::to_string(error)+
            " ("+std::system_category().message(error)+
            "), attempts="+std::to_string(attempts)+"; previous and pending files retained");
#else
        std::error_code error;
        std::filesystem::rename(pending,target,error);
        if(!error)return attempts;
        throw std::runtime_error("Cannot commit planning archive '"+target.u8string()+
            "' from '"+pending.u8string()+"': "+error.message());
#endif
    }
}
}
