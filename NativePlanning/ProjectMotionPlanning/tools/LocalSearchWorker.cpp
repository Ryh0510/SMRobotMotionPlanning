#include "LocalSearchProbe.h"
#include <NativePlanning/ProjectMotionPlanning/ExternalPlanningJson.h>
#include <SimulationRuntime/ProjectSimulationRuntime.h>
#include <nlohmann/json.hpp>
#include <fstream>
#include <iostream>
#include <cmath>
#include <chrono>
int main(int argc,char** argv) {
 using Json=nlohmann::json;
 try {
  if(argc!=3)throw std::runtime_error("Expected frozen project and scene context");
  const auto project=std::filesystem::absolute(std::filesystem::u8path(argv[1]));
  simulation_runtime::ProjectSimulationRuntime runtime;
  const auto loaded=runtime.loadProjectFile(project);
  if(!loaded.success)throw std::runtime_error(loaded.message);
  const auto& document=runtime.document();
  auto cache=std::make_shared<rws_native_planning::CandidateValidationCache>();
  rws_native_planning::local_search_probe::Context local;
  std::cout<<Json{{"type","ready"},{"protocol",1},{"context",argv[2]}}.dump()<<std::endl;
  std::string line,previousClearance;
  while(std::getline(std::cin,line)) {
   if(line.empty())continue;
   const auto task=Json::parse(line);
   if(task.value("stop",false))break;
   if(task.at("context").get<std::string>()!=argv[2])throw std::runtime_error("Scene context mismatch");
   const auto requestPath=std::filesystem::u8path(task.at("request").get<std::string>());
   std::ifstream input(requestPath);
   if(!input)throw std::runtime_error("Cannot read request");
   const std::string text((std::istreambuf_iterator<char>(input)),{});
   const auto request=Json::parse(text);
   const bool independent=request.value("control_points_only",false) && request.value("independent_points_only",false) && request.value("ik_cached_candidates_only",false);
   if((!request.contains("interior_probe_anchors") && !independent) || request.contains("workpiece") || request.contains("workpiece_collision_links"))
       throw std::runtime_error("Worker accepts fixed-scene anchored trajectory queries only");
   local.reuse=task.value("reuse",true);local.early=false;
   local.hits=local.checks=local.samples=0;local.q.clear();local.reason.clear();
   local.risks=task.value("risk_times",std::vector<double>{});
   for(double value:local.risks)if(!std::isfinite(value))throw std::runtime_error("Invalid history time");
   const auto clearance=Json{{"enabled",request.value("minimum_clearance_enabled",false)},
       {"minimum",request.value("minimum_clearance_m",0.0)}}.dump();
   if(clearance!=previousClearance){local.passed.clear();local.failed.clear();local.rejected.clear();cache->passed.clear();previousClearance=clearance;}
   local.keys.clear();
   auto context=request;context.erase("points");context.erase("interior_probe_anchors");
   for(std::size_t i=0;!independent && i+1<request.at("points").size();++i)
     local.keys.push_back(Json{{"scene",argv[2]},{"edge",i},{"context",context},{"points",Json::array({request["points"][i],request["points"][i+1]})},{"anchors",Json::array({request["interior_probe_anchors"][i],request["interior_probe_anchors"][i+1]})}}.dump());
   std::string result;
   {
    rws_native_planning::local_search_probe::Scope scope(local);
    const auto progress=[&](const std::string& event) {
        auto value=Json::parse(event,nullptr,false);
        if(value.is_discarded())value=Json{{"type","native_log"},{"message",event}};
        std::cout<<Json{{"type","progress"},{"serial",task.at("serial")},{"value",value}}.dump()<<std::endl;
    };
    const auto cancelFile=std::filesystem::u8path(task.value("cancel_file",task.value("experiment_cancel_file",std::string())));
    bool cancelled=false;
    auto lastCheck=std::chrono::steady_clock::now()-std::chrono::seconds(1);
    const auto stop=[&]() {
        const auto now=std::chrono::steady_clock::now();
        if(!cancelled && !cancelFile.empty() && now-lastCheck>=std::chrono::milliseconds(10)) {
            lastCheck=now;cancelled=std::filesystem::exists(cancelFile);
        }
        return cancelled;
    };
    result=rws_native_planning::runExternalPlanningJson(document,project.parent_path(),text,requestPath.parent_path(),stop,progress,cache,"",argv[2]);
   }
   auto report=Json::parse(result);
   report["local_search_probe"]={{"version",1},{"partial",local.early},{"hits",local.hits},{"checks",local.checks},{"samples",local.samples}};
   if(local.early)report["local_search_probe"]["witness"]={{"time_s",local.time},{"q_rad",local.q},{"reason",local.reason},{"edge",local.edge}};
   std::ofstream output(std::filesystem::u8path(task.at("result").get<std::string>()));
   output<<report.dump();output.close();
   if(!output)throw std::runtime_error("Cannot save report");
   std::cout<<Json{{"type","completed"},{"serial",task.at("serial")},{"context",argv[2]}}.dump()<<std::endl;
  }
 }catch(const std::exception& e){std::cout<<Json{{"type","error"},{"error",e.what()}}.dump()<<std::endl;return 2;}
 return 0;
}
