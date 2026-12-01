#pragma once
#include <SimulationProject/ProjectDocument.h>
#include <filesystem>
#include <functional>
#include <string>

namespace rws_native_planning {
std::string importTrajectoryCandidateArchive(const std::string& serialized);
// Native desktop/CLI entry. No Python, browser or IPC service is required.
std::string runTrajectoryOptimization(const simulation_project::ProjectDocument& document,
    const std::filesystem::path& base, const std::string& request,
    const std::filesystem::path& outputDirectory, std::function<bool()> cancelled = {},
    std::function<void(const std::string&)> progress = {});
}
