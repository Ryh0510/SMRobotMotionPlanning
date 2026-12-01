#pragma once
#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#include <algorithm>
#include <filesystem>
#include <string>
#include <vector>
#include <stdexcept>
#pragma comment(lib, "advapi32.lib")

namespace rws_native_planning::detail::cuda_runtime {
using Path = std::filesystem::path;

inline std::wstring environment(const wchar_t* name) {
    const auto size = GetEnvironmentVariableW(name, nullptr, 0);
    if (!size) return {};
    std::wstring value(size, L'\0');
    const auto copied = GetEnvironmentVariableW(name, value.data(), size);
    if (!copied || copied >= size) return {};
    value.resize(copied);
    return value;
}

inline std::wstring registry(HKEY hive, const wchar_t* key, const wchar_t* name) {
    DWORD size = 0;
    if (RegGetValueW(hive, key, name, RRF_RT_REG_SZ | RRF_RT_REG_EXPAND_SZ, nullptr, nullptr, &size) != ERROR_SUCCESS)
        return {};
    std::wstring value(size / sizeof(wchar_t), L'\0');
    if (RegGetValueW(hive, key, name, RRF_RT_REG_SZ | RRF_RT_REG_EXPAND_SZ, nullptr, value.data(), &size) != ERROR_SUCCESS)
        return {};
    value.resize(wcslen(value.c_str()));
    return value;
}

inline void append(std::vector<Path>& paths, const Path& path) {
    // Never turn an absent/relative installation path into a working-directory search.
    if (!path.empty() && path.is_absolute() && std::find(paths.begin(), paths.end(), path) == paths.end())
        paths.push_back(path);
}

inline std::vector<int> version(const Path& path) {
    std::vector<int> result;
    int part = 0; bool digit = false;
    for (auto c : path.filename().wstring()) {
        if (c >= L'0' && c <= L'9') { part = std::min(part, 10000) * 10 + (c - L'0'); digit = true; }
        else if (digit) { result.push_back(part); part = 0; digit = false; }
    }
    if (digit) result.push_back(part);
    return result;
}

inline void installations(std::vector<Path>& roots, const Path& parent) {
    if (!parent.is_absolute()) return;
    std::error_code error;
    std::vector<Path> found;
    std::filesystem::directory_iterator it(parent, error), end;
    for (; !error && it != end; it.increment(error)) {
        if (it->is_directory(error) && !it->path().filename().wstring().empty() &&
            it->path().filename().wstring().front() == L'v') found.push_back(it->path());
    }
    std::sort(found.begin(), found.end(), [](const Path& a, const Path& b) { return version(a) > version(b); });
    for (const auto& path : found) append(roots, path);
}

inline std::vector<Path> toolkitRoots() {
    std::vector<Path> roots;
    wchar_t executable[32768];
    const DWORD executableLength = GetModuleFileNameW(nullptr, executable, 32768);
    if(executableLength > 0 && executableLength < 32768)
        append(roots, Path(std::wstring(executable, executableLength)).parent_path());
    append(roots, environment(L"CUDA_PATH"));
    append(roots, environment(L"CUDA_HOME"));
    // Also discover versioned variables left by multiple Toolkit installations.
    if (auto block = GetEnvironmentStringsW()) {
        std::vector<Path> versioned;
        for (auto item = block; *item; item += wcslen(item) + 1) {
            if (_wcsnicmp(item, L"CUDA_PATH_V", 11) == 0) {
                if (auto equal = wcschr(item, L'=')) append(versioned, equal + 1);
            }
        }
        FreeEnvironmentStringsW(block);
        std::sort(versioned.begin(), versioned.end(), [](const Path& a, const Path& b) { return version(a) > version(b); });
        for (const auto& path : versioned) append(roots, path);
    }
    // Read persisted configuration too: an already-running desktop may have stale environment variables.
    append(roots, registry(HKEY_CURRENT_USER, L"Environment", L"CUDA_PATH"));
    append(roots, registry(HKEY_LOCAL_MACHINE, L"SYSTEM\\CurrentControlSet\\Control\\Session Manager\\Environment", L"CUDA_PATH"));
    const wchar_t* key = L"SOFTWARE\\NVIDIA Corporation\\GPU Computing Toolkit\\CUDA";
    HKEY cuda = nullptr;
    if (RegOpenKeyExW(HKEY_LOCAL_MACHINE, key, 0, KEY_READ, &cuda) == ERROR_SUCCESS) {
        std::vector<Path> registered;
        for (DWORD index = 0;; ++index) {
            wchar_t name[256]; DWORD count = 256;
            const auto status = RegEnumKeyExW(cuda, index, name, &count, nullptr, nullptr, nullptr, nullptr);
            if (status == ERROR_NO_MORE_ITEMS) break;
            if (status != ERROR_SUCCESS) break;
            const auto subkey = std::wstring(key) + L"\\" + name;
            append(registered, registry(HKEY_LOCAL_MACHINE, subkey.c_str(), L"InstallDir"));
        }
        RegCloseKey(cuda);
        std::sort(registered.begin(), registered.end(), [](const Path& a, const Path& b) { return version(a) > version(b); });
        for (const auto& path : registered) append(roots, path);
    }
    for (const auto* variable : {L"ProgramW6432", L"ProgramFiles"}) {
        const Path base = environment(variable);
        if (!base.empty()) installations(roots, base / L"NVIDIA GPU Computing Toolkit" / L"CUDA");
    }
    // Bounded standard-directory checks on local drives, including moved E: installations.
    wchar_t drives[512];
    const auto count = GetLogicalDriveStringsW(512, drives);
    if (count && count < 512) for (auto drive = drives; *drive; drive += wcslen(drive) + 1) {
        if (GetDriveTypeW(drive) != DRIVE_FIXED) continue;
        installations(roots, Path(drive) / L"Program Files" / L"NVIDIA GPU Computing Toolkit" / L"CUDA");
        installations(roots, Path(drive) / L"CUDA");
    }
    return roots;
}

inline int supportedArchitecture(HMODULE module, int capability) {
    using Query = int(*)(int*);
    auto countQuery = reinterpret_cast<Query>(GetProcAddress(module, "nvrtcGetNumSupportedArchs"));
    auto listQuery = reinterpret_cast<Query>(GetProcAddress(module, "nvrtcGetSupportedArchs"));
    if (!countQuery || !listQuery) return capability;
    int count = 0;
    if (countQuery(&count) || count <= 0 || count > 1024) return 0;
    std::vector<int> supported(count);
    if (listQuery(supported.data())) return 0;
    int selected = 0;
    for (auto value : supported) if (value <= capability) selected = std::max(selected, value);
    return selected;
}

inline HMODULE loadNvrtc(const std::vector<Path>& roots, HMODULE& builtins, Path* loaded = nullptr,
    int capability = 0, int* architecture = nullptr) {
    builtins = nullptr;
    std::string attempts;
    for (const auto& root : roots) {
        if (!root.is_absolute()) continue;
        for (const auto& directory : {root / L"bin" / L"x64", root / L"bin", root / L"cuda"}) {
            std::error_code error;
            std::filesystem::directory_iterator it(directory, error), end;
            for (; !error && it != end; it.increment(error)) {
                const auto file = it->path();
                const auto name = file.filename().wstring();
                if (name.rfind(L"nvrtc64_", 0) != 0 || file.extension() != L".dll" || !it->is_regular_file(error)) continue;
                const HMODULE module = LoadLibraryExW(file.c_str(), nullptr,
                    LOAD_LIBRARY_SEARCH_DLL_LOAD_DIR | LOAD_LIBRARY_SEARCH_SYSTEM32);
                if (module) {
                    const int selected = capability ? supportedArchitecture(module, capability) : 0;
                    if (capability && !selected) {
                        attempts += " [" + file.u8string() + ": Toolkit does not support GPU compute_" + std::to_string(capability) + "]";
                        FreeLibrary(module);
                        continue;
                    }
                    using Version = int(*)(int*, int*);
                    auto getVersion = reinterpret_cast<Version>(GetProcAddress(module, "nvrtcVersion"));
                    int major = 0, minor = 0;
                    if (getVersion && getVersion(&major, &minor) == 0) {
                        const auto companion = directory / (L"nvrtc-builtins64_" + std::to_wstring(major) + std::to_wstring(minor) + L".dll");
                        // NVRTC opens this lazily by basename. Preload the matching sibling
                        // so its internal loader also works without editing PATH globally.
                        builtins = LoadLibraryExW(companion.c_str(), nullptr,
                            LOAD_LIBRARY_SEARCH_DLL_LOAD_DIR | LOAD_LIBRARY_SEARCH_SYSTEM32);
                        if (builtins) {
                            if (loaded) *loaded = file;
                            if (architecture) *architecture = selected;
                            return module;
                        }
                        attempts += " [" + companion.u8string() + ": Win32 " + std::to_string(GetLastError()) + "]";
                    } else attempts += " [" + file.u8string() + ": nvrtcVersion unavailable]";
                    FreeLibrary(module);
                    continue;
                }
                attempts += " [" + file.u8string() + ": Win32 " + std::to_string(GetLastError()) + "]";
            }
        }
    }
    throw std::runtime_error("NVRTC unavailable: searched packaged cuda runtime, CUDA environment, registry and installed Toolkits (bin/x64, bin)." + attempts);
}
} // namespace rws_native_planning::detail::cuda_runtime
#endif
