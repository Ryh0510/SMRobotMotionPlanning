#include "NativeCollisionWorkflow.h"
#include "IndexedSinglePointSeedGrid.h"
#include "NativeIntervalRepair.h"
#include <iostream>
#include <set>
using J=nlohmann::json;
namespace {
void require(bool ok,const char* why){if(!ok)throw std::runtime_error(why);}
J input(){J q={{"points",J::array()},{"interval_repair_rounds",16},{"point_search_rounds",16},{"spray_distance_adjustment_range_mm",100.}};
for(int i=0;i<2;++i)q["points"].push_back({{"position_m",{.01*i,0.,0.}},{"quaternion_xyzw",{0.,0.,0.,1.}},{"time_s",double(i)},{"point_type",1},
 {"spray",{{"target_mm",{10.*i,0.,60.}},{"axis_tool",{0.,0.,1.}},{"distance_mm",60.},{"source_distance_mm",60.}}}});return q;}
J controls(const J& q,bool safe){J layers=J::array();for(std::size_t i=0;i<q["points"].size();++i){const auto& p=q["points"][i];layers.push_back({{"point_index",i},{"ik_valid_candidates",1},{"candidates",J::array({{{"valid",safe},{"ik_valid",true},{"rejection",safe?"":"collision"},{"min_distance_m",safe?.02:0.},
 {"native_fk_tcp_pose",{{"position_m",p["position_m"]},{"quaternion_xyzw",p["quaternion_xyzw"]}}}}})}});}return {{"success",safe},{"candidate_layers",layers}};}
}
int main(){try{
 using namespace rws_native_planning::detail;
 const double maxAngle[]={30,80,80,80,80,80,80,80},angleStep[]={2,5,5,5,3,3,2,5},distance[]={40,20,40,50,80,100,100,100},distanceStep[]={4,5,5,5,3,3,3,5},roll[]={10,30,65,65,65,65,80,85},rollStep[]={2,3,5,5,5,3,2,5};
 const std::size_t counts[]={137025,332775,411075,3034584,6231735};
 for(int round=1;round<=8;++round){
  const int i=round-1;const auto s=intervalSearchStage(round);require(s.index==i+1,"eight independent stages");
  J q;applyIntervalSearchStage(q,round,100.);require(q["point_search_max_angle_deg"]==maxAngle[i] && q["point_search_step_angle_deg"]==angleStep[i] && q["point_search_step_distance_mm"]==distanceStep[i] && q["point_search_roll_half_range_deg"]==roll[i] && q["point_search_roll_step_deg"]==rollStep[i],"exact authorized stage parameters");
  require(!q["streaming_point_coverage"].get<bool>(),"no streaming candidate generation");
  auto bounds=intervalDistanceBounds(60.,100.,round);
  IndexedSinglePointSeedGrid grid(Eigen::Vector3d::UnitZ(),Eigen::Vector3d::UnitX(),Eigen::Vector3d::UnitY(),maxAngle[i],angleStep[i],.06,bounds.first,bounds.second,distanceStep[i],rollStep[i],roll[i]);
  if(i==0)require(grid.size()==171864u,"first stage covers exact complete grids without reducing batches");
  if(i>=1 && i<6)require(grid.size()==counts[i-1],"full candidate count for 60 mm source and 100 mm page authorization");
  for(const double authorization:{0.,12.,50.,80.,100.,200.}) {
   const auto t=intervalSearchTelemetry(round,authorization);
   const double expected=authorization*distance[i]/100.;
   require(std::abs(t["distance_adjustment_mm"].get<double>()-expected)<1e-10,"stage uses the exact page percentage");
   require(t["minimum_distance_adjustment_mm"]==0.,"UI reports zero minimum amplitude");
   require(t["distance_adjustment_percent"]==distance[i] && t["stage_count"]==9,"percentage and nine total rounds published");
   auto bounds=intervalDistanceBounds(300.,authorization,round);
   require(std::abs(bounds.first-(300.-expected)*.001)<1e-12 && std::abs(bounds.second-(300.+expected)*.001)<1e-12,"immutable source distance bounds");
  }
  std::cout<<"round "<<round<<" complete geometric candidates "<<grid.size()<<'\n';
 }
 // Page amplitude 50 mm: verify exact complete geometric grid sizes.
 for(const int round:{7,8}) {
  const auto stage=intervalSearchStage(round);const auto bounds=intervalDistanceBounds(60.,50.,round);
  IndexedSinglePointSeedGrid grid(Eigen::Vector3d::UnitZ(),Eigen::Vector3d::UnitX(),Eigen::Vector3d::UnitY(),80.,stage.angleStepDeg,.06,bounds.first,bounds.second,stage.distanceStepMm,stage.rollStepDeg,stage.rollHalfRangeDeg);
  require(grid.size()==(round==7?12740004u:532875u),"rebalanced final stages exact candidate count at page amplitude 50 mm");
 }
 require(intervalRepairBudget(16)==9 && intervalRepairBudget(1)==1,"nine-round hard ceiling preserves smaller budgets");
 bool invalid=false;try{intervalRepairBudget(0);}catch(...){invalid=true;}require(invalid,"invalid zero budget rejected");

 // Safe candidates alone must never certify the complete interpolated interval.
 // Every interval scan stays colliding; round nine has no spherical search.
 J saved,progress=J::array();std::set<int> roundsSeen;int maximumStage=0;
 const auto unresolved=[](){return J{{"success",false},{"collision_intervals",1},{"collision_samples",9},{"safe_intervals",0},{"unknown_samples",0},{"ik_failed_samples",0},
 {"collision_ranges",J::array({{{"edge_index",0},{"start_sample",1},{"end_sample",9}}})}};};
 auto evaluate=[&](const J& q){if(q.value("native_interval_scan",false))return unresolved();if(q.value("single_point_coverage",false)){
   const int stage=q.at("interval_search_stage").get<int>();maximumStage=std::max(maximumStage,stage);require(stage>=1 && stage<=8,"native scheduler applied progressive search");
   const auto& p=q["points"][0];const auto bounds=intervalDistanceBounds(p["spray"].value("source_distance_mm",60.),100.,stage);
   require(q["point_search_min_distances_m"][0]==bounds.first && q["point_search_max_distances_m"][0]==bounds.second,"endpoint and internal bounds match stage");
  }return controls(q,true);};
 auto r=runNativeCollisionWorkflow(input(),evaluate,[&](const std::string& text){auto p=J::parse(text);if(p.value("stage",std::string())=="interval_repair"){
   const int round=p.value("interval_repair_round",0);if(round)roundsSeen.insert(round);require(p.value("round_budget",0)==9,"telemetry budget is actual hard ceiling");
   if(p.contains("interval_search_parameters"))require(p["interval_search_parameters"]["stage"]==std::clamp(round,1,9),"UI native stage telemetry matches real round");
  }progress.push_back(p);},[&](const J& q){saved=q;},{});
 require(!r.value("success",true) && !r.value("final_review_passed",false),"safe anchors cannot certify colliding intervals");
 require(r["interval_repair_round_budget"]==9 && r["interval_round_limit"]==9 && roundsSeen.size()==9 && *roundsSeen.rbegin()==9,"all nine workflow rounds");
 require(r["repair_history"].size()==9 && r["repair_history"].back()["phase"]=="saved_candidate_retry","final round records candidate retry even with no alternatives");
 require(r["collision_samples"]==9 && r["outcome"]=="best_available" && !r.contains("failure_reason") && r["repaired_request"].contains("points"),"budget completion and best unqualified geometry retained");
 require(saved["collision_workflow_state"]["interval_round"]==10 && maximumStage==8,"checkpoint stores consumed budget and final spherical stage");

 // Resuming a consumed round must not restart the budget; early success must stop searching.
 auto resumed=input();resumed["collision_workflow_state"]={{"policy_version",2},{"control_round",6},{"interval_round",7},{"phase","intervals"}};
 std::set<int> resumedRounds;
 auto resumedResult=runNativeCollisionWorkflow(resumed,evaluate,[&](const std::string& text){auto p=J::parse(text);if(p.value("stage",std::string())=="interval_repair")resumedRounds.insert(p.value("interval_repair_round",0));},[](const J&){},{});
 require(resumedRounds==std::set<int>({7,8,9}) && !resumedResult.value("success",true),"resume preserves consumed rounds and runs final candidate stage");
 require(saved["collision_workflow_state"].contains("search_policy_migrations"),"migration evidence persisted");
 auto migrated=input();migrated["collision_workflow_state"]={{"policy_version",2},{"control_round",6},{"interval_round",7},{"phase","intervals"},{"interval_search_policy","progressive_5_stage_v1"},{"search_cache",{{"obsolete",nullptr}}},{"anchor_clearance_limits",{{"obsolete",.01}}}};
 std::set<int> migratedRounds;
 auto migratedResult=runNativeCollisionWorkflow(migrated,evaluate,[&](const std::string& text){auto p=J::parse(text);if(p.value("stage",std::string())=="interval_repair")migratedRounds.insert(p.value("interval_repair_round",0));},[&](const J& q){saved=q;},{});
 require(migratedRounds==std::set<int>({7,8,9}),"policy migration preserves consumed six rounds");
 require(!saved["collision_workflow_state"]["search_cache"].contains("obsolete") && !saved["collision_workflow_state"]["anchor_clearance_limits"].contains("obsolete"),"obsolete search caches and ceilings invalidated");
 require(saved["collision_workflow_state"]["search_policy_migrations"].size()==1,"policy migration recorded once");
 auto seven=input();seven["interval_repair_rounds"]=7;
 seven["collision_workflow_state"]={{"policy_version",2},{"control_round",6},{"interval_round",5},{"phase","intervals"},
  {"interval_search_policy","percentage_7_stage_v4"},{"history",J::array({{{"round",4},{"phase","full_interval_repair"}}})}};
 std::set<int> newStages;
 auto nine=runNativeCollisionWorkflow(seven,[&](const J& q){
  if(q.value("single_point_coverage",false))newStages.insert(q.at("interval_search_stage").get<int>());
  else if(!q.value("native_interval_scan",false))return controls(q,false);
  return evaluate(q);},[](const std::string&){},[&](const J& q){saved=q;},{});
 require(newStages==std::set<int>({1,2,3,4,5,6,7,8}) && nine["interval_round_limit"]==9,"v4 migration includes revised first stage");
 require(saved["collision_workflow_state"]["legacy_search_history"].back()["next_interval_round"]==5 && saved["collision_workflow_state"]["legacy_search_history"].back()["history"][0]["round"]==4,"v4 migration archives consumed interval evidence");
 for(const char* oldPolicy:{"percentage_9_stage_pool_retry_v5","percentage_9_stage_then_pool_v6","percentage_8_stage_then_pool_v7","percentage_8_stage_then_pool_v8"}) {
  auto old=input();old["interval_repair_rounds"]=10;
  old["collision_workflow_state"]={{"policy_version",2},{"control_round",6},{"interval_round",7},{"phase","intervals"},
   {"interval_search_policy",oldPolicy},{"history",J::array({{{"round",6}}})}};
  std::set<int> stages;int initialValidations=0;
  runNativeCollisionWorkflow(old,[&](const J& q){
   if(q.value("single_point_coverage",false))stages.insert(q.at("interval_search_stage").get<int>());
   else if(!q.value("native_interval_scan",false))++initialValidations;
   return evaluate(q);},[](const std::string&){},[&](const J& q){saved=q;},{});
  require(stages==std::set<int>({1,2,3,4,5,6,7,8}),"changed first round runs when resuming an older policy");
  require(initialValidations==1,"resume only revalidates the current control poses");
  require(saved["collision_workflow_state"]["legacy_search_history"].back()["policy"]==oldPolicy,"previous policy history is archived");
 }
 migrated["collision_workflow_state"]["interval_round"]=10;int exhaustedSearches=0;
 auto exhausted=runNativeCollisionWorkflow(migrated,[&](const J& q){if(q.value("single_point_coverage",false))++exhaustedSearches;return evaluate(q);},[](const std::string&){},[](const J&){},{});
 require(exhaustedSearches==0 && !exhausted.value("success",true),"exhausted legacy budget cannot restart at one");

 auto oldEight=input();oldEight["collision_workflow_state"]={{"policy_version",2},{"control_round",6},{"interval_round",10},{"phase","intervals"},{"interval_search_policy","percentage_8_stage_v2"}};
 int oldEightSearches=0;
 auto oldEightResult=runNativeCollisionWorkflow(oldEight,[&](const J& q){if(q.value("single_point_coverage",false))++oldEightSearches;return evaluate(q);},[](const std::string&){},[](const J&){},{});
 require(oldEightSearches==0 && oldEightResult["outcome"]=="best_available" && oldEightResult["interval_round_limit"]==9,"old checkpoint ends without another spherical search");
 auto currentPolicyResume=input();currentPolicyResume["collision_workflow_state"]={{"policy_version",2},{"control_round",1},{"interval_round",8},{"phase","intervals"},{"interval_search_policy","percentage_7_stage_v3"}};
 std::set<int> currentPolicyStages;
 auto currentPolicyResult=runNativeCollisionWorkflow(currentPolicyResume,[&](const J& q){if(q.value("single_point_coverage",false)){
  currentPolicyStages.insert(q.at("interval_search_stage").get<int>());
  require(q["point_search_step_angle_deg"]==5. && q["point_search_step_distance_mm"]==5. && q["point_search_roll_half_range_deg"]==85. && q["point_search_roll_step_deg"]==5.,"in-progress round eight migrates to latest parameters");
 }return evaluate(q);},[](const std::string&){},[](const J&){},{});
 require(currentPolicyStages==std::set<int>({8}) && currentPolicyResult["outcome"]=="best_available","current policy migration preserves consumed rounds");
 bool repaired=false;int searches=0,finalScans=0;
 auto earlyEvaluate=[&](const J& q){if(q.value("native_interval_scan",false)){
  if(!repaired)return unresolved();++finalScans;return J{{"success",true},{"collision_intervals",0},{"collision_samples",0},{"safe_intervals",1},{"unknown_samples",0},{"ik_failed_samples",0}};
 }if(q.value("single_point_coverage",false)){++searches;require(q["interval_search_stage"]==1,"first stage only on early success");repaired=true;}return controls(q,true);};
 auto early=runNativeCollisionWorkflow(input(),earlyEvaluate,[](const std::string&){},[](const J&){},{});
 require(early.value("success",false) && early.value("final_review_passed",false) && searches==1 && finalScans>=2,"early success still requires full interval and independent final review");

 auto fallbackInput=input();
 fallbackInput["minimum_clearance_enabled"]=true;
 fallbackInput["minimum_clearance_m"]=.008;
 fallbackInput["interval_repair_rounds"]=7;
 double scannedFallback=0.;
 int lastEndpointSearch=0;
 const auto fallbackResult=runNativeCollisionWorkflow(fallbackInput,[&](const J& q) {
  const bool final=q.value("cnt_v2_final_review",false);
  require(q.at("minimum_clearance_m")== (final?0.:.008),"Only CNTv2 final review drops the configured clearance");
  if(q.value("native_interval_scan",false)) {
   require(!q.contains("clearance_fallback_floor_m"),"The fallback floor must stay out of dense review");
   for(const auto& p:q.at("points")) {
    const auto gap=p.value("collision_search_clearance_m",0.);
    if(gap>0. && gap<.008) {
     require(lastEndpointSearch==6 && !p.value("collision_clearance_qualified",true),
      "Below-threshold poses can only be tried after round six and remain unqualified");
     scannedFallback=std::max(scannedFallback,gap);
    }
   }
   return unresolved();
  }
  auto result=controls(q,true);
  if(!q.value("single_point_coverage",false))return result;
  const int stage=q.at("interval_search_stage").get<int>();
  const double gap=stage==3?.0078:stage==5?.0069:.0071;
  require(q.at("clearance_fallback_floor_m")==.007,"Spherical searches screen the exact one-millimetre band");
  for(const auto& p:q.at("points"))if(!p.contains("collision_parent_edge"))lastEndpointSearch=stage;
  for(auto& layer:result.at("candidate_layers")) {
   auto& candidate=layer.at("candidates").front();
   candidate["valid"]=false;
   candidate["rejection"]="clearance_violation";
   candidate["min_distance_m"]=gap;
  }
  return result;
 },[](const std::string&){},[](const J&){},{});
 require(lastEndpointSearch==6 && scannedFallback==.0078 &&
  !fallbackResult.value("success",true) && !fallbackResult.value("final_review_passed",false),
  "Round seven must reuse the largest earlier clearance without qualifying an unresolved interval");

 std::vector<int> retriedStages;
 int activeStage=0,successfulScans=0;
 bool rejectedTrial=false;
 auto retried=runNativeCollisionWorkflow(input(),[&](const J& q)->J {
  if(q.value("native_interval_scan",false)) {
   if(activeStage==1 && q["points"].size()>2) {
    rejectedTrial=true;
    return {{"success",false},{"error","Invalid trial timestamps"},
     {"diagnostics",J::array({{{"code","invalid_trajectory"}}})}};
   }
   if(activeStage==3) {
    ++successfulScans;
    return {{"success",true},{"collision_intervals",0},{"collision_samples",0},
     {"unknown_samples",0},{"ik_failed_samples",0}};
   }
   return unresolved();
  }
  if(q.value("single_point_coverage",false)) {
   const int stage=q.at("interval_search_stage").get<int>();
   if(stage!=activeStage){activeStage=stage;retriedStages.push_back(stage);}
   if(stage==2)return {{"success",false},{"candidate_layers",J::array()}};
  }
  return controls(q,true);
 },[](const std::string&){},[](const J&){},{});
 require(rejectedTrial && retriedStages==std::vector<int>({1,2,3}) &&
  successfulScans==2 && retried.value("final_review_passed",false),
  "Reject invalid proposals, advance through an empty round, then independently review the next improvement");
 require(retried.at("repair_history").at(0).at("phase")=="invalid_trial_rejected",
  "Record invalid trial diagnostics without treating them as a GPU failure");
 const double precisionMax[]={30,80,80,80,80,60,80,80};
 const double precisionAngle[]={1,3,3,2,2,1,1,1};
 const double precisionDistance[]={20,40,60,80,100,80,100,100};
 const double precisionRoll[]={10,30,65,65,85,65,85,85};
 const double precisionRollStep[]={1,2,2,2,2,1,2,1};
 for(int round=1;round<=8;++round) {
  const auto s=intervalSearchStage(round,true);const auto i=round-1;
  require(s.maxAngleDeg==precisionMax[i] && s.angleStepDeg==precisionAngle[i] &&
   intervalDistanceAdjustment(round,100.,true)==precisionDistance[i] && s.distanceStepMm==2. &&
   s.rollHalfRangeDeg==precisionRoll[i] && s.rollStepDeg==precisionRollStep[i],"Precision interval geometry schedule");
 }
 const J safeScan={{"success",true},{"collision_intervals",0},{"collision_samples",0},
  {"unknown_samples",0},{"ik_failed_samples",0}};
 auto precisionInput=input();precisionInput["precision_search_enabled"]=true;
 const auto skipPrecision=runNativeCollisionWorkflow(precisionInput,[&](const J& q){
  require(!q.value("single_point_coverage",false),"Qualified defaults must skip all spherical searches");
  return q.value("native_interval_scan",false)?safeScan:controls(q,true);
 },[](const std::string&){},[](const J&){},{});
 require(skipPrecision["final_review_passed"]==true && skipPrecision["precision_interval_rounds_completed"]==0 &&
  skipPrecision["precision_control_rounds_completed"]==0,"Default success skips both precision passes");

 std::vector<int> preciseControls,preciseIntervals;
 int repeatedStandard=0;
 J lastProgress,resumeCheckpoint;
 const auto publish=[&](const std::string& event){lastProgress=J::parse(event);};
 auto upgrade=r.at("repaired_request");upgrade["precision_search_enabled"]=true;
 bool paused=false;
 const auto searchFail=[&](const J& q) {
  require(!q.contains("precision_search_enabled"),"Precision flag must stay out of compute requests");
  if(q.value("native_interval_scan",false))return unresolved();
  if(q.value("single_point_coverage",false)) {
   if(q.value("interval_search_policy",std::string())==precisionIntervalSearchPolicy) {
    const int stage=q.at("interval_search_stage").get<int>();
    if(preciseIntervals.empty() || preciseIntervals.back()!=stage)preciseIntervals.push_back(stage);
   } else if(!q.contains("interval_search_stage"))preciseControls.push_back(lastProgress.at("control_round").get<int>());
   else ++repeatedStandard;
  }
  return controls(q,false);
 };
 runNativeCollisionWorkflow(upgrade,searchFail,publish,[&](const J& q){
  resumeCheckpoint=q;
  if(q.at("collision_workflow_state").at("precision_control_round")==4)paused=true;
 },[&](){return paused;});
 require(preciseControls==std::vector<int>({1,2,3}) && preciseIntervals.empty(),
  "Upgrade searches only the remaining controls and can pause inside precision");
 const auto precisionResult=runNativeCollisionWorkflow(resumeCheckpoint,searchFail,publish,[](const J&){},{});
 require(preciseControls==std::vector<int>({1,2,3,4,5,6,7,8,9,10}) &&
  preciseIntervals==std::vector<int>({1,2,3,4,5,6,7,8}) && repeatedStandard==0,
  "Resume completes both precision sweeps without repeating standard rounds");
 const auto& finalCheckpoint=precisionResult.at("repaired_request");
 require(precisionResult["outcome"]=="best_available" && precisionResult["precision_interval_rounds_completed"]==9 &&
  precisionResult.at("repair_history").back().at("search_pass")=="precision" &&
  precisionResult.at("repair_history").back().at("phase")=="saved_candidate_retry","Precision P9 revisits saved poses");
 require(finalCheckpoint.at("collision_workflow_state").at("precision_control_round")==11 &&
  finalCheckpoint.at("collision_workflow_state").at("precision_interval_round")==10,"Checkpoint retains consumed precision rounds");
 for(const auto& layer:finalCheckpoint.at("candidate_layers"))
  require(layer.at("poses").size()<=51,"Each original can have at most fifty extra poses");
 for(const auto& item:finalCheckpoint.at("collision_workflow_state").at("search_cache").items()) {
  const auto key=J::parse(item.key());
  require(!key.contains("precision_search_enabled") && !key.contains("candidate_layers") &&
   !key.contains("collision_workflow_state") && !key.contains("interval_search_stage"),"Precision cache excludes session metadata");
 }
 bool precisionSafe=false;int precisionSearches=0,precisionReviews=0;
 auto intervalEarly=r.at("repaired_request");intervalEarly["precision_search_enabled"]=true;
 const auto preciseEarly=runNativeCollisionWorkflow(intervalEarly,[&](const J& q) {
  if(q.value("native_interval_scan",false)) {
   if(!precisionSafe)return unresolved();
   ++precisionReviews;return safeScan;
  }
  if(q.value("single_point_coverage",false)) {
   require(q.at("interval_search_policy")==precisionIntervalSearchPolicy && q.at("interval_search_stage")==1,
    "A passing precision round skips the rest of the selected pass");
   ++precisionSearches;precisionSafe=true;
  }
  return controls(q,true);
 },[](const std::string&){},[](const J&){},{});
 require(preciseEarly["final_review_passed"]==true && precisionSearches==1 && precisionReviews==2,
  "Precision early exit requires independent 1 mm review");
 // The historical headless repair flag must advance after an empty tier too.
 std::vector<int> legacyStages;
 auto legacyEvaluate=[&](const J& q){if(q.value("native_interval_scan",false))return unresolved();
  require(q.value("native_gpu_ik",false),"legacy repair requires real CUDA path");
  require(q.value("collision_endpoint_coverage_only",false),"legacy interval search permits the authorized 85 degree roll");
  require(!q.value("minimum_clearance_enabled",true) && q.value("minimum_clearance_m",-1.)==0.,"legacy search preserves disabled page clearance");
  legacyStages.push_back(q.at("interval_search_stage").get<int>());
  require(!q.value("streaming_point_coverage",true),"legacy entry keeps complete batches");
  return J{{"success",false},{"candidate_layers",J::array()}};
 };
 auto legacy=repairNativeIntervals(input(),legacyEvaluate);
 require(legacyStages.size()==8 && legacyStages[0]==1 && legacyStages[1]==2 && legacyStages[2]==3 && legacyStages[3]==4,"empty legacy candidates advance through stages");
 for(std::size_t i=0;i<legacyStages.size();++i)require(legacyStages[i]==int(i)+1,"legacy entry uses all eight distinct stages");
 require(!legacy.value("success",true) && legacy["interval_repair_round_budget"]==8 && legacy["outcome"]=="best_available" && !legacy.contains("failure_reason"),"legacy eight-round exhaustion stays unqualified");
 // Legacy repair must use the immutable interpolated reference and the shared
 // two-tier reduction when choosing the new point to send to path review.
 for(const bool qualified:{true,false}) {
  auto ranked=input();ranked["interval_repair_rounds"]=1;ranked["derive_interpolated_spray_targets"]=true;
  ranked["minimum_clearance_enabled"]=true;ranked["minimum_clearance_m"]=.005;
  for(auto& point:ranked["points"]) {
   point["original_pose"]={{"position_m",point["position_m"]},{"quaternion_xyzw",point["quaternion_xyzw"]}};
   point["position_m"][1]=.03;
  }
  int reviews=0;
  auto outcome=repairNativeIntervals(ranked,[&](const J& q)->J {
   if(q.value("native_interval_scan",false)) {
    if(++reviews==1)return unresolved();
    const auto& inserted=q["points"][1];
    require(std::abs(inserted["position_m"][1].get<double>()-(qualified?.04:.005))<1e-12,"Wrong interval anchor selected by two-tier score");
    require(inserted["collision_clearance_qualified"]==qualified,"Interval anchor qualification changed during scoring");
    return qualified?J{{"success",true}}:unresolved();
   }
   require(q["points"][0]["original_pose"]["position_m"][1]==0.,"Interval anchor ranking shifted from original trajectory");
   require(std::abs(q["points"][0]["position_m"][1].get<double>()-.03)<1e-12,"Search seed left repaired segment spray ray");
   const auto candidate=[&](double gap,double y,bool collision=false) {
    auto pose=q["points"][0]["original_pose"];pose["position_m"][1]=y;
    return J{{"sampled_spray_distance_mm",y==.04?60.:65.},{"valid",qualified&&!collision},{"ik_valid",true},{"min_distance_m",gap},
      {"rejection",collision?"state_in_collision":qualified?"":"clearance_violation"},{"native_fk_tcp_pose",pose}};
   };
   auto candidates=qualified?J::array({candidate(.007,.04),candidate(.006,.001)}):
      J::array({candidate(.0039,0.),candidate(.0049,.005)});
   candidates.push_back(candidate(.02,0.,true));
   return {{"candidate_layers",J::array({{{"point_index",0},{"candidates",candidates}}})}};
  });
  require(reviews==2 && outcome.value("success",false)==qualified,"Anchor must be reviewed and a clearance fallback must remain unqualified");
 }
 std::cout<<"Eight percentage stages, exact full candidate counts, page authorization, endpoint/internal policy, nine-round completion, resume and early independent review passed.\n";return 0;
}catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}}
