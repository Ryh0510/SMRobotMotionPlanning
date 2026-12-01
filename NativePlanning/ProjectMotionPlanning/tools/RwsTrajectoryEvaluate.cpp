#include <NativePlanning/ProjectMotionPlanning/ExternalPlanningJson.h>
#include <NativePlanning/ProjectMotionPlanning/VirtualBaffleEnvironment.h>
#include <SimulationRuntime/ProjectSimulationRuntime.h>
#include <nlohmann/json.hpp>
#include <atomic>
#include <csignal>
#include <fstream>
#include <iostream>
#include <string>
#include <unordered_map>
#include "NativeIntervalRepair.h"
#include "NativeCandidatePoolRetry.h"

namespace {
std::atomic_bool cancelRequested{false};
static_assert(std::atomic_bool::is_always_lock_free);

void requestCancellation(int) {
    cancelRequested.store(true, std::memory_order_relaxed);
}

struct Arguments {
    std::filesystem::path project;
    std::filesystem::path request;
    std::filesystem::path output;
    std::string model;
};

bool parseArguments(int argc, char** argv, Arguments& args) {
    // Keep the historical positional form usable by existing scripts.
    if (argc == 4 && std::string(argv[1]).rfind("--", 0) != 0) {
        args.project = std::filesystem::u8path(argv[1]);
        args.request = std::filesystem::u8path(argv[2]);
        args.output = std::filesystem::u8path(argv[3]);
        return true;
    }
    for (int i = 1; i < argc; ++i) {
        const std::string option = argv[i];
        if (option == "--help" || option == "-h") return false;
        if (i + 1 >= argc) return false;
        const auto value = std::filesystem::u8path(argv[++i]);
        if (option == "--project") args.project = value;
        else if (option == "--request") args.request = value;
        else if (option == "--output") args.output = value;
        else if (option == "--model") args.model = value.u8string();
        else return false;
    }
    return !args.project.empty() && !args.request.empty() && !args.output.empty();
}

void printUsage() {
    std::cerr << "Usage: RwsTrajectoryEvaluate --project <scene.sys.json> "
                 "--request <request.json> --output <report.json> [--model <robot_id>]\n"
                 "       RwsTrajectoryEvaluate <scene.sys.json> <request.json> <report.json>\n";
}
}

int main(int argc,char** argv)
{
    Arguments args;
    if(!parseArguments(argc, argv, args)) { printUsage(); return 2; }
    std::signal(SIGINT, requestCancellation);
#ifdef SIGBREAK
    std::signal(SIGBREAK, requestCancellation);
#endif
    nlohmann::json report;
    try {
        const auto project=std::filesystem::absolute(args.project);
        simulation_runtime::ProjectSimulationRuntime runtime;
        const auto loaded=runtime.loadProjectFile(project);
        if(!loaded.success) throw std::runtime_error(loaded.message);
        if(args.request == "--baffle-diagnostics") {
            rws_native_planning::VirtualBaffleEnvironment baffles;baffles.build(runtime);std::string reason;
            const bool valid=baffles.validState(runtime,0,reason);report=baffles.status();report["success"]=report.value("error",std::string()).empty();report["state_valid"]=valid;report["state_diagnostic"]=reason;
        } else {
        std::ifstream input(args.request);
        if(!input) throw std::runtime_error("Cannot read request file.");
        auto request = nlohmann::json::parse(std::string((std::istreambuf_iterator<char>(input)),{}));
        if (!args.model.empty()) request["robot_id"] = args.model;
        const auto evaluate=[&](const nlohmann::json& nativeRequest) {
            return nlohmann::json::parse(rws_native_planning::runExternalPlanningJson(runtime.document(),
                project.parent_path(),nativeRequest.dump(),std::filesystem::absolute(args.request).parent_path(),
                [] { return cancelRequested.load(std::memory_order_relaxed); },
                [](const std::string& event){std::cout<<event<<std::endl;}));
        };
        if(request.value("candidate_pool_retry_experiment",false))report=retryNativeCandidatePools(request,evaluate);
        else report=request.value("repair_collision_intervals",false)?repairNativeIntervals(request,evaluate):evaluate(request);
        }
    } catch(const std::exception& e) {report={{"success",false},{"retry_workpiece_pose",false},{"error",e.what()}};}
    if(report.value("collision_workflow",false) && report.value("final_review_completed",false)) {
        auto trajectory=report.at("repaired_request");
        trajectory.erase("collision_workflow_state");
        trajectory["validation_policy"]="cnt_v2_4ms_collision_only_v1";
        trajectory["final_review_passed"]=report.value("final_review_passed",false);
        trajectory["collision_ranges"]=report.value("collision_ranges",nlohmann::json::array());
        trajectory["collision_clearance_policy"]={{"version",1},{"enabled",false},{"minimum_m",0.}};
        const auto path=args.output.parent_path()/(args.output.stem().u8string()+"-trajectory.json");
        std::ofstream finalOutput(path);
        if(!finalOutput || !(finalOutput<<trajectory.dump(2)<<'\n'))return 2;
        report["final_trajectory_file"]=std::filesystem::absolute(path).u8string();
    }
    std::ofstream output(args.output);
    if(!output) return 2;
    output<<report.dump(2)<<'\n';
    if(!output) return 2;
    return report.value("success",false) || (report.value("outcome",std::string())=="best_available" && !report.contains("error"))?0:(report.contains("error")?2:1);
}
