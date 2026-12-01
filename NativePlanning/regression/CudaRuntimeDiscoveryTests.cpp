#include "CudaRuntimeDiscovery.h"
#include "CudaSeedSolver.h"
#include <fstream>
#include <iostream>
#include <cstdlib>

using namespace rws_native_planning;
using namespace rws_native_planning::detail;
static void require(bool ok, const char* message) { if (!ok) throw std::runtime_error(message); }

int main() {
    try {
        const auto fixture = std::filesystem::temp_directory_path() /
            ("rws-cuda-discovery-" + std::to_string(GetCurrentProcessId()));
        std::filesystem::create_directories(fixture / "v13.9");
        std::filesystem::create_directories(fixture / "v13.10");
        struct Cleanup { std::filesystem::path path; ~Cleanup() { std::error_code e; std::filesystem::remove_all(path, e); } } cleanup{fixture};
        std::vector<cuda_runtime::Path> versions;
        cuda_runtime::installations(versions, fixture);
        require(versions.size() == 2 && versions[0].filename() == "v13.10", "Numeric Toolkit version ordering");
        cuda_runtime::installations(versions, fixture / "absent");
        require(versions.size() == 2, "Missing directories do not abort discovery");
        cuda_runtime::append(versions, "relative/path");
        require(versions.size() == 2, "Working-directory search forbidden");

        const auto oldPath = cuda_runtime::environment(L"CUDA_PATH");
        struct Restore { std::wstring value; ~Restore() { SetEnvironmentVariableW(L"CUDA_PATH", value.empty() ? nullptr : value.c_str()); } } restore{oldPath};
        SetEnvironmentVariableW(L"CUDA_PATH", (fixture / "stale-toolkit").c_str());
        const auto roots = cuda_runtime::toolkitRoots();
        cuda_runtime::Path loaded;
        HMODULE builtins = nullptr;
        const auto module = cuda_runtime::loadNvrtc(roots, builtins, &loaded);
        require(module != nullptr, "Stale environment falls back to installed Toolkit");
        std::cout << "Discovered NVRTC: " << loaded.u8string() << '\n';
        wchar_t companionName[32768];
        require(GetModuleFileNameW(builtins, companionName, 32768) != 0, "Builtins path available");
        const cuda_runtime::Path companion(companionName);
        FreeLibrary(module);
        FreeLibrary(builtins);
        for (const auto& layout : {std::filesystem::path("bin"), std::filesystem::path("bin/x64")}) {
            const auto root = fixture / (layout == "bin" ? "legacy" : "modern");
            const auto directory = root / layout;
            std::filesystem::create_directories(directory);
            for (const auto& source : {loaded, companion}) {
                std::error_code error;
                std::filesystem::create_hard_link(source, directory / source.filename(), error);
                if (error) std::filesystem::copy_file(source, directory / source.filename());
            }
            cuda_runtime::Path selected;
            const auto runtime = cuda_runtime::loadNvrtc({fixture / "missing", root}, builtins, &selected);
            require(selected.parent_path() == directory, "Both Toolkit DLL layouts load with their sibling builtins");
            FreeLibrary(runtime); FreeLibrary(builtins);
        }
        try {
            const auto unsupported = cuda_runtime::loadNvrtc(roots, builtins, nullptr, 1);
            FreeLibrary(unsupported); FreeLibrary(builtins);
            throw std::logic_error("Unsupported GPU must be rejected");
        } catch (const std::runtime_error& error) {
            require(std::string(error.what()).find("does not support GPU") != std::string::npos,
                "Unsupported candidates produce a useful error after discovery");
        }
        SetEnvironmentVariableW(L"CUDA_PATH", nullptr);

        // Execute the production GPU IK kernel with an exact identity-chain root.
        ModelChainKinematics::DeviceDescription model;
        model.fixed = model.base = model.tool = {1,0,0,0,0,1,0,0,0,0,1,0,0,0,0,1};
        model.axes = {0,0,1}; model.weights.resize(6); model.offsets = {0}; model.movable = {0};
        const std::vector<double> zero(6, 0), lower(6, -1), upper(6, 1);
        const auto output = CudaSeedSolver::solve(model, Eigen::Matrix4d::Identity(), {zero}, lower, upper, 2, {});
        require(output.size() == 1 && output[0] == zero, "Production GPU IK kernel executes without CUDA_PATH");
        std::vector<double> entries(74, 0);
        for (int link = 0; link < 2; ++link) {
            for (int i = 0; i < 4; ++i) entries[link*37+5*i] = entries[link*37+16+5*i] = 1;
            entries[link*37+32+link] = 1; // Independent prismatic X/Y branches.
            entries[link*37+35] = 2;
        }
        const auto frames = CudaSeedSolver::coordinatedForward(entries, model.base, 1, 1, {.25,-.5});
        require(frames.size() == 64 && frames[3] == .25 && frames[23] == .25 &&
            frames[35] == -.5 && frames[55] == -.5, "Production CUDA FK returns correct batched branch transforms");
        std::cout << "Automatic discovery and actual CUDA IK kernel passed (no CPU fallback).\n";
        // Optional large-batch stress used by the development constraint gate.
        // The production driver caps one launch at 32768 seeds, so exercise the
        // same chunking contract used by callers instead of allocating an
        // unbounded device workspace.
        if (const char* stress = std::getenv("RWS_CUDA_STRESS_POINTS")) {
            const auto requested = std::stoull(stress);
            require(requested > 0, "RWS_CUDA_STRESS_POINTS must be positive");
            std::size_t completed = 0;
            while (completed < requested) {
                const auto count = std::min<std::size_t>(32768, requested - completed);
                std::vector<Eigen::Matrix4d> goals(count, Eigen::Matrix4d::Identity());
                CudaSeedSolver::Roots batchSeeds(count, zero);
                const auto roots = CudaSeedSolver::solveMany(model, goals, batchSeeds, lower, upper, 2, {}, 1e-6, 1e-6);
                require(roots.size() == count, "Large-batch GPU IK result count mismatch");
                completed += count;
            }
            std::cout << "Large-batch GPU IK stress passed: " << completed << " points.\n";
        }
        return 0;
    } catch (const std::exception& error) { std::cerr << error.what() << '\n'; return 1; }
}
