#pragma once

#include <filesystem>
#include <string>
#include <vector>

namespace rws_native_planning
{

enum class CdfJointAngleUnit
{
    Degrees,
    Radians
};

struct CdfJointAnglePoint
{
    double timeSeconds = 0.0;
    std::vector<double> jointAnglesDegrees;
};

struct CdfJointAngleImportResult
{
    bool success = false;
    std::string sourceName;
    CdfJointAngleUnit sourceUnit = CdfJointAngleUnit::Degrees;
    std::vector<std::string> jointNames;
    std::vector<CdfJointAnglePoint> points;
    std::vector<std::string> diagnostics;

    std::string message() const;
};

class ProjectCdfJointAngleImporter
{
public:
    static CdfJointAngleImportResult importFile(const std::filesystem::path& path);
};

} // namespace rws_native_planning
