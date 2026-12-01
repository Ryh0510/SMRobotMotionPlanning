#include "NativeCollisionWorkflow.h"
#include <iostream>
#include "IndexedSinglePointSeedGrid.h"
#include "NativeBatchMemoryBudget.h"
using J=nlohmann::json;
static void require(bool ok,const char* message){if(!ok)throw std::runtime_error(message);}

// Exercise the production orchestration with controlled safety measurements.
// Modes cover endpoints, inserted helpers, and a newly unsafe adjacent edge.
static J scanEvidence(J report,const J& request) {
    J metrics=J::array();
    for(std::size_t e=0;e+1<request["points"].size();++e) {
        int bad=request.value("candidate_pool_retry_trial_batch",false)?100:0;
        for(const auto& r:report.value("unresolved_ranges",report.value("collision_ranges",J::array())))
            if(r.at("edge_index")==e)bad+=r.at("end_sample").get<int>()-r.at("start_sample").get<int>()+1;
        metrics.push_back({{"physical_collision_samples",0},{"clearance_violation_samples",bad},{"unknown_samples",0},{"ik_failed_samples",0}});
    }
    report["edge_safety_metrics"]=metrics;report["native_gpu_ik_enabled"]=true;
    report["acceleration"]={{"gpu_calls",1},{"gpu_seeds",100},{"gpu_max_batch",100},{"openmp_workers",2}};
    return report;
}
static void verifyMeasuredRepairQueue(int mode) {
    J q={{"points",J::array()},{"minimum_clearance_enabled",true},{"minimum_clearance_m",.005},
        {"point_search_rounds",1},{"interval_repair_rounds",8},{"spray_distance_adjustment_range_mm",100.},
        {"collision_workflow_state",{{"policy_version",2},{"interval_round",7},{"phase","intervals"}}}};
    for(int i=0;i<6;++i)q["points"].push_back({{"position_m",{.01*i,0.,0.}},
        {"quaternion_xyzw",{0.,0.,0.,1.}},{"time_s",0.4+0.025*i},{"point_type",1},
        {"spray",{{"target_mm",{10.*i,0.,60.}},{"axis_tool",{0.,0.,1.}},
            {"distance_mm",60.},{"source_distance_mm",60.}}}});
    int stage=0,searches=0,scans=0;bool helper=false,sawFallbackScan=false,checkedNext=false;
    J saved;
    auto evaluate=[&](const J& request)->J {
        if(request.value("native_interval_scan",false)) {
            if(request.value("candidate_pool_retry_trial_batch",false))return scanEvidence(J::object(),request);
            ++scans;std::vector<int> edges;
            const auto& repaired = request["points"];
            for(const auto& point : repaired) {
                const auto id = point.value("collision_control_id", -1);
                if(!point.contains("collision_parent_edge")) {
                    if(id < 0 || std::abs(point["time_s"].get<double>() - (0.4+0.025*id)) >= 1e-9)
                        throw std::runtime_error("Interval repair must preserve original timestamps for control " +
                            std::to_string(id) + ", got " + point.at("time_s").dump() +
                            " in stage " + std::to_string(stage));
                } else {
                    const double x = point["original_pose"]["position_m"][0].get<double>();
                    require(std::abs(point["time_s"].get<double>() - (0.4+2.5*x)) < 1e-9,
                        "Inserted interval points must interpolate source timestamps");
                }
            }
            if(stage==0)edges={0,3};
            else if(stage==7)edges=helper?std::vector<int>{mode==2?1:0}:std::vector<int>{mode==2?1:0,3};
            J ranges=J::array();for(int edge:edges)ranges.push_back({{"edge_index",edge},{"start_sample",1},{"end_sample",2}});
            for(const auto& p:request["points"])if(p.value("collision_clearance_status",std::string())=="clearance_insufficient") {
                require(p["position_m"][2].get<double>()>.0005,"Fallback must replace the current trajectory before its scan");
                sawFallbackScan=true;
            }
            return scanEvidence({{"success",edges.empty()},{"collision_intervals",edges.size()},{"collision_samples",2*edges.size()},
                {"physical_collision_samples",0},{"clearance_violation_samples",2*edges.size()},
                {"unknown_intervals",0},{"unknown_samples",0},{"ik_failed_samples",0},
                {"safe_intervals",request["points"].size()-1-edges.size()},{"unresolved_ranges",ranges}},request);
        }
        const bool search=request.value("single_point_coverage",false);
        if(search) {
            stage=request.at("interval_search_stage").get<int>();++searches;
            const bool helperSearch=request["points"][0].contains("collision_parent_edge");
            if(stage==7 && helperSearch) {
                require(request["points"].size()==2,"Every unresolved independent interval must reach helper search in the same round, despite a fallback endpoint");
                helper=true;
            }
            if(stage==8) {
                require(sawFallbackScan,"Next round must follow an actual scan, including clearance-only fallback updates");
                require(request["points"].size()==2,"Next search must exclude the repaired independent interval");
                const double x=request["points"][0]["position_m"][0].get<double>();
                require(helper && x<.02,"Next queue must come from latest ranges, exclude repaired independent intervals, and include unsafe neighbors");
                checkedNext=true;
            }
        }
        J layers=J::array();
        for(std::size_t i=0;i<request["points"].size();++i) {
            const auto& p=request["points"][i];
            const double x=p["position_m"][0].get<double>();
            const bool fallback=search && stage==7 && (mode==1?(helper && x<.02):(!helper && std::abs(x)<1e-9));
            J position=p["position_m"];if(search)position[2]=.001*stage;
            J c={{"valid",!fallback},{"ik_valid",true},{"q_rad",{0.,0.,0.,0.,0.,0.}},
                {"rejection",fallback?"clearance_violation":""},{"min_distance_m",fallback?.0045:.02},
                {"native_fk_tcp_pose",{{"position_m",position},{"quaternion_xyzw",p["quaternion_xyzw"]}}}};
            layers.push_back({{"point_index",i},{"ik_valid_candidates",1},{"candidates",J::array({c})}});
        }
        return {{"success",true},{"candidate_layers",layers}};
    };
    auto result=runNativeCollisionWorkflow(q,evaluate,[](const std::string&){},[&](const J& state){saved=state;},{});
    require(result.value("success",false) && result.value("final_review_passed",false),"Repair queue regression must pass independent final review");
    require(checkedNext && sawFallbackScan && scans>=4,"Fallbacks and shrinking queues must be independently scanned");
    require(searches==3 && helper,"Fallbacks must never skip same-round helpers; safe independent edges must leave the next search");
    for(const auto& layer:saved["candidate_layers"])for(const auto& pose:layer["poses"])if(!pose.value("original",false))
        for(const auto& c:pose["configurations"])require(c["min_distance_m"].get<double>()>.005,"Unqualified fallback must not enter safe candidate pool");
    J history=J::array();for(const auto& row:result["repair_history"])if(row.value("phase",std::string())=="full_interval_repair")history.push_back(row);
    require(history[0].value("validation_pending",true)==false && history[0]["collision_intervals"]==1,
        "Round history must describe measured remaining intervals, not old scan counts");
    require(history[0].value("phase",std::string())=="full_interval_repair" && history[0].value("helper_search_points",0)==2,
        "A completed round includes endpoint recheck AND helper repair despite clearance fallbacks");
    if(mode==2)require(history[0].value("newly_unsafe_input_intervals",0)==1,
        "Newly unsafe original neighbor must be repaired in this round and retained in the measured next queue");
}

// A mandatory fallback in one group must not disable rollback of a worse
// qualified endpoint or helper in another group.
static void verifyFallbackAndIndependentRollback() {
    J q={{"points",J::array()},{"minimum_clearance_enabled",true},{"minimum_clearance_m",.005},
        {"point_search_rounds",1},{"interval_repair_rounds",7},{"spray_distance_adjustment_range_mm",100.},
        {"collision_workflow_state",{{"policy_version",2},{"interval_round",7},{"phase","intervals"}}}};
    for(int i=0;i<6;++i)q["points"].push_back({{"position_m",{.01*i,0.,0.}},
        {"quaternion_xyzw",{0.,0.,0.,1.}},{"time_s",double(i)},{"point_type",1},
        {"spray",{{"target_mm",{10.*i,0.,60.}},{"axis_tool",{0.,0.,1.}},
            {"distance_mm",60.},{"source_distance_mm",60.}}}});
    auto evaluate=[](const J& request)->J {
        if(request.value("native_interval_scan",false)) {
            std::size_t edge3=3;bool worse=false;
            for(std::size_t i=0;i<request["points"].size();++i) {
                const auto& p=request["points"][i];
                if(p.value("collision_control_id",-1)==3) {edge3=i;worse=worse || p["position_m"][2].get<double>()>.0005;}
                if(p.value("collision_parent_edge",-1)==3)worse=true;
            }
            return scanEvidence({{"success",false},{"collision_intervals",2},{"collision_samples",worse?6:4},
                {"unknown_samples",0},{"ik_failed_samples",0},{"safe_intervals",request["points"].size()-3},
                {"unresolved_ranges",J::array({{{"edge_index",0},{"start_sample",1},{"end_sample",2}},
                    {{"edge_index",edge3},{"start_sample",1},{"end_sample",worse?4:2}}})}},request);
        }
        const bool search=request.value("single_point_coverage",false);J layers=J::array();
        for(std::size_t i=0;i<request["points"].size();++i) {
            const auto& p=request["points"][i];const bool fallback=search && !p.contains("collision_parent_edge") &&
                std::abs(p["position_m"][0].get<double>())<1e-9;
            J position=p["position_m"];if(search)position[2]=.001;
            layers.push_back({{"point_index",i},{"candidates",J::array({{{"valid",!fallback},{"ik_valid",true},
                {"q_rad",{0.,0.,0.,0.,0.,0.}},{"rejection",fallback?"clearance_violation":""},
                {"min_distance_m",fallback?.0045:.02},{"native_fk_tcp_pose",{{"position_m",position},{"quaternion_xyzw",p["quaternion_xyzw"]}}}}})}});
        }
        return {{"success",true},{"candidate_layers",layers}};
    };
    const auto result=runNativeCollisionWorkflow(q,evaluate,[](const std::string&){},[](const J&){},{});
    require(!result.value("success",true),"Fallback and unresolved edges cannot be certified safe");
    J h;for(const auto& row:result["repair_history"])if(row.value("phase",std::string())=="full_interval_repair"){h=row;break;}
    require(h.value("helper_search_points",0)==2 && h.value("endpoint_candidate_rejected",false) && h.value("anchor_candidates_rejected",false),
        "Fallback must allow helpers AND both independent regression checks");
    bool fallbackRetained=false,endpointRestored=false;
    for(const auto& p:result["repaired_request"]["points"]) {
        if(p.value("collision_control_id",-1)==0)fallbackRetained=p["position_m"][2].get<double>()>.0005;
        if(p.value("collision_control_id",-1)==3)endpointRestored=std::abs(p["position_m"][2].get<double>())<1e-9;
        require(p.value("collision_parent_edge",-1)!=3,"Worse qualified helper must be rejected independently");
    }
    require(fallbackRetained && endpointRestored,"Rollback must retain the mandatory fallback and restore the worse independent endpoint");
}

static void verifyTransitionBSprayDistance()
{
    const std::vector<int> roles{2, 1, 0, 0, 2, 1, 2, 1, 0, 2, 1, 2, 0, 2};
    const std::set<std::size_t> expectedB{0, 6, 11};
    J input = {{"points", J::array()}, {"point_search_rounds", 4}, {"interval_repair_rounds", 1},
        {"spray_distance_adjustment_range_mm", 20.0}, {"point_search_step_distance_mm", 7.0}};
    for(std::size_t i = 0; i < roles.size(); ++i) {
        input["points"].push_back({{"position_m", {.01*i, 0., 0.}},
            {"quaternion_xyzw", {0., 0., 0., 1.}}, {"time_s", double(i)}, {"point_type", roles[i]},
            {"spray", {{"target_mm", {10.*i, 0., 60.}}, {"axis_tool", {0., 0., 1.}},
                {"distance_mm", 60.}, {"source_distance_mm", 60.}}}});
    }

    int controlSearches = 0;
    bool sawIntervalEndpoint = false, sawInsertedPoint = false;
    const auto evaluate = [&](const J& q) {
        if(q.value("native_interval_scan", false)) {
            const auto ranges = sawInsertedPoint ? J::array() :
                J::array({{{"edge_index", 0}, {"start_sample", 3}, {"end_sample", 7}}});
            return scanEvidence({{"success", sawInsertedPoint}, {"collision_intervals", ranges.size()},
                {"collision_samples", ranges.size()}, {"unknown_samples", 0}, {"ik_failed_samples", 0},
                {"unresolved_ranges", ranges}}, q);
        }
        const bool search = q.value("single_point_coverage", false);
        const bool interval = q.value("collision_endpoint_coverage_only", false);
        if(search && !interval) {
            ++controlSearches;
            require(q.at("point_search_step_distance_mm") == (controlSearches <= 3 ? 7. : 5.),
                "Initial rounds read the configured step and the expansion uses the stage step");
        }
        J layers = J::array();
        for(std::size_t i = 0; i < q.at("points").size(); ++i) {
            const auto& point = q["points"][i];
            if(search) {
                const bool inserted = point.contains("collision_parent_edge");
                const auto original = std::llround(point["position_m"][0].get<double>() * 100.0);
                const double multiplier = !inserted && expectedB.count(original) ? 3.0 : 1.0;
                const double halfWidthMm = (interval ? 8.0 : controlSearches == 4 ? 10.0 : 0.0) * multiplier;
                require(std::abs(q["point_search_min_distances_m"][i].get<double>() - (.060 - .001*halfWidthMm)) < 1e-9 &&
                    std::abs(q["point_search_max_distances_m"][i].get<double>() - (.060 + .001*halfWidthMm)) < 1e-9,
                    "Only original transition B controls triple the search half-width around the source distance");
                if(interval && !inserted) sawIntervalEndpoint = true;
                if(interval && inserted) sawInsertedPoint = true;
            }
            const bool safe = controlSearches >= 4;
            layers.push_back({{"point_index", i}, {"candidates", J::array({{{"valid", safe}, {"ik_valid", true},
                {"rejection", safe ? "" : "collision"}, {"min_distance_m", safe ? .02 : -1.},
                {"q_rad", {0., 0., 0., 0., 0., 0.}},
                {"native_fk_tcp_pose", {{"position_m", point["position_m"]},
                    {"quaternion_xyzw", point["quaternion_xyzw"]}}}}})}});
        }
        return J{{"success", controlSearches >= 4}, {"candidate_layers", layers}};
    };
    const auto result = runNativeCollisionWorkflow(input, evaluate, [](const std::string&){}, [](const J&){}, {});
    require(result.value("success", false) && result.value("transition_b_controls", 0) == 3 &&
        controlSearches == 4 && sawIntervalEndpoint && sawInsertedPoint, "Both search stages exercise the transition B policy");
    for(const auto& point : result["repaired_request"]["points"]) {
        const auto id = point.at("collision_control_id").get<std::size_t>();
        require(point.value("collision_transition_b", false) == (expectedB.count(id) > 0),
            "Persisted transition B marks belong only to the matching original controls");
    }
}

int main(){try {
    for(int mode=0;mode<3;++mode)verifyMeasuredRepairQueue(mode);
    verifyFallbackAndIndependentRollback();
    verifyTransitionBSprayDistance();
    // Independent legacy generator is the oracle for every indexed seed, including
    // endpoint bounds, off-grid source distances and the inclusive roll endpoint.
    for(double angle:{0.,30.,80.}) {
        const auto old=rws_native_planning::detail::generateSinglePointSeeds(Eigen::Vector3d::UnitZ(),Eigen::Vector3d::UnitX(),Eigen::Vector3d::UnitY(),angle,3.,.06,.001,.146,3.,3.,65.);
        const rws_native_planning::detail::IndexedSinglePointSeedGrid indexed(Eigen::Vector3d::UnitZ(),Eigen::Vector3d::UnitX(),Eigen::Vector3d::UnitY(),angle,3.,.06,.001,.146,3.,3.,65.);
        require(old.size()==indexed.size(),"Indexed memory batches must preserve full candidate count");
        for(std::size_t begin=0;begin<old.size();begin+=1379) {
            const auto end=std::min(old.size(),begin+1379);
            for(auto i=begin;i<end;++i) {
                const auto seed=indexed.at(i),ref=old[i];
                require(seed.direction==ref.direction && seed.theta==ref.theta && seed.phi==ref.phi && seed.distance==ref.distance && seed.roll==ref.roll,"Native batch boundaries must neither omit nor duplicate candidates");
            }
        }
    }
    require(rws_native_planning::detail::nativeBatchHostBudgetBytes()>0,"Host 80% memory budget available");
    J input={{"points",J::array()},{"point_search_rounds",16},{"interval_repair_rounds",16},
        {"spray_distance_adjustment_range_mm",86.},{"point_search_roll_step_deg",5.}};
    for(int i=0;i<2;++i)input["points"].push_back({{"position_m",{.01*i,0.,0.}},
        {"quaternion_xyzw",{0.,0.,0.,1.}},{"time_s",double(i)},{"point_type",1},
        {"spray",{{"target_mm",{10.*i,0.,60.}},{"axis_tool",{0.,0.,1.}},
            {"distance_mm",60.},{"source_distance_mm",60.}}}});
    int controlSearches=0,intervalSearches=0;bool controlsSafe=false,repairSafe=false;
    J progress=J::array(),saved;
    auto evaluate=[&](const J& q)->J {
        require(!q.contains("candidate_layers") && !q.contains("collision_workflow_state"),"Compute requests must exclude archives before copy/cache/transport");
        require(!q.contains("transition_forward_axis"),"The TCP preview axis does not enter the collision evaluator");
        for(const auto& point:q.at("points"))
            require(!point.contains("collision_forward_direction"),"Legacy half-space data does not constrain repair");
        if(q.value("native_interval_scan",false))return {{"success",repairSafe},
            {"collision_intervals",repairSafe?0:1},{"collision_samples",repairSafe?0:1},
            {"safe_intervals",repairSafe?1:0},{"unknown_samples",0},{"ik_failed_samples",0},
            {"collision_ranges",repairSafe?J::array():J::array({{{"edge_index",0},{"start_sample",5},{"end_sample",5}}})}};
        const bool search=q.value("single_point_coverage",false),interval=q.value("collision_endpoint_coverage_only",false);
        if(search && !interval){
            ++controlSearches;controlsSafe=controlSearches>=6;
            require(q.at("point_search_roll_step_deg")==5. && q.at("point_search_roll_half_range_deg")==45.,
                "All single-point rounds use a 45-degree roll range and the configured roll step");
            const double adjustment[]={0.,0.,0.,43.,51.6,68.8};
            require(controlSearches<=6,"Unexpected extra single-point search");
            const double delta=adjustment[controlSearches-1];
            require(std::abs(q.at("point_search_min_distances_m")[0].get<double>()-(60.-delta)*.001)<1e-9 &&
                std::abs(q.at("point_search_max_distances_m")[0].get<double>()-(60.+delta)*.001)<1e-9,
                "Single-point distance window must preserve its signed bounds in each round");
            if(controlSearches>=4)require(q.at("point_search_step_distance_mm")== (controlSearches==4?5.:3.),
                "Single-point round 4 uses 5 mm steps and later rounds use 3 mm");
        }
        if(search && interval){
            ++intervalSearches;repairSafe=true;
            require(q.at("point_search_max_angle_deg")==rws_native_planning::detail::intervalSearchStage(q.at("interval_search_stage").get<int>()).maxAngleDeg,"Interval angle matches authorized stage");
            require(q.at("point_search_roll_half_range_deg")==rws_native_planning::detail::intervalSearchStage(q.at("interval_search_stage").get<int>()).rollHalfRangeDeg,"Interval roll authorization");
            require(q.at("point_search_step_angle_deg")==rws_native_planning::detail::intervalSearchStage(q.at("interval_search_stage").get<int>()).angleStepDeg &&
                q.at("point_search_step_distance_mm")==rws_native_planning::detail::intervalSearchStage(q.at("interval_search_stage").get<int>()).distanceStepMm &&
                q.at("point_search_roll_step_deg")==rws_native_planning::detail::intervalSearchStage(q.at("interval_search_stage").get<int>()).rollStepDeg,"Progressive interval steps");
            require(q.at("point_search_min_distances_m")[0]==rws_native_planning::detail::intervalDistanceBounds(60.,86.,q.at("interval_search_stage").get<int>()).first &&
                q.at("point_search_max_distances_m")[0]==rws_native_planning::detail::intervalDistanceBounds(60.,86.,q.at("interval_search_stage").get<int>()).second,"Progressive distance clipped by page authorization");
        }
        J layers=J::array();
        for(std::size_t i=0;i<q.at("points").size();++i){
            const auto& p=q.at("points")[i];const bool safe=controlsSafe || interval;
            layers.push_back({{"point_index",i},{"ik_valid_candidates",1},{"candidates",J::array({{
                {"valid",safe},{"ik_valid",true},{"rejection",safe?"":"collision"},{"min_distance_m",safe?.02:0.},
                {"native_fk_tcp_pose",{{"position_m",p.at("position_m")},{"quaternion_xyzw",p.at("quaternion_xyzw")}}}}})}});
        }
        return {{"success",controlsSafe || interval},{"candidate_layers",layers}};
    };
    const auto run=[&](const J& q){return runNativeCollisionWorkflow(q,evaluate,[&](const std::string& s){progress.push_back(J::parse(s));},[&](const J& s){saved=s;},{});};
    auto legacyAxisInput=input;
    legacyAxisInput["transition_forward_axis"]="+X";
    legacyAxisInput["points"][0]["collision_forward_direction"]={1.,0.,0.};
    auto result=run(legacyAxisInput);
    require(result.value("success",false) && controlSearches==6 && intervalSearches==1,"Six control rounds must not consume interval budget");
    bool first=false;for(const auto& p:progress)if(p.value("stage",std::string())=="interval_repair"){
        require(p.value("workflow_policy_version",0)==2 && p.value("interval_repair_round",0)==1 && p.value("round_budget",0)==9,"True independent first round telemetry");first=true;
    }
    require(first && saved["collision_workflow_state"]["control_round"]==6,"Independent control checkpoint");
    require(saved["collision_workflow_state"]["search_cache_key_version"]==3,"Compact exact-input cache version");
    for(auto it=saved["collision_workflow_state"]["search_cache"].begin();it!=saved["collision_workflow_state"]["search_cache"].end();++it) {
        const auto key=J::parse(it.key());
        require(!key.contains("candidate_layers") && !key.contains("collision_workflow_state") && key.at("points").size()==1,
            "Cache keys must contain one search input and no full-trajectory candidate archive");
    }
    require(result["repaired_request"].contains("collision_workflow_state"),"Final report must remain resumable");
    require(!saved["collision_workflow_state"].contains("pose_pools") && saved["collision_workflow_state"]["pose_pool_storage"]=="candidate_layers",
        "Candidate pools must have only one checkpoint representation");
    const auto resumePools=saved;const auto beforeLayers=saved["candidate_layers"];const int beforeSearches=controlSearches;
    const auto restored=run(resumePools);
    require(restored.value("success",false) && saved["candidate_layers"].size()==beforeLayers.size() && controlSearches==beforeSearches,
        "Safe archived candidates survive resume without another spherical search");
    for(std::size_t layer=0;layer<beforeLayers.size();++layer) {
        const auto& before=beforeLayers[layer]["poses"];const auto& after=saved["candidate_layers"][layer]["poses"];
        require(before.size()==after.size(),"Resume must not duplicate candidate poses");
        for(std::size_t pose=0;pose<before.size();++pose)
            require(before[pose]["point"]["position_m"]==after[pose]["point"]["position_m"] &&
                before[pose]["point"]["quaternion_xyzw"]==after[pose]["point"]["quaternion_xyzw"],
                "Resume preserves candidate geometry while refreshing validation metadata");
    }

    auto bloated=input;bloated["candidate_layers"]=J::array({std::string(1024*1024,'x')});
    bloated["precision_search_enabled"]=true;
    bloated["collision_workflow_state"]={{"search_cache",{{std::string(1024*1024,'z'),nullptr}}}};
    const auto compact=rws_native_planning::detail::collisionWorkflowComputeRequest(bloated);
    require(compact==input,"Archive size must not affect exact computation inputs");

    require(saved["collision_workflow_state"]["interval_round"]==2,"Resume records next interval round");
    // A legacy round six checkpoint keeps geometry and historical evidence,
    // invalidates its obsolete search cache and begins the new interval policy at one.
    auto legacy=input;legacy["collision_workflow_state"]={{"round",6},{"history",J::array({{{"round",5}}})},
        {"search_cache",{{"obsolete",nullptr}}}};
    intervalSearches=0;repairSafe=false;progress=J::array();result=run(legacy);
    require(result.value("success",false) && intervalSearches==1,"Legacy migration executes fixed interval search");
    require(saved["collision_workflow_state"]["legacy_search_history"].size()==1 &&
        !saved["collision_workflow_state"]["search_cache"].contains("obsolete"),"Legacy evidence retained; obsolete cache removed");
    auto oldRayPolicy=legacy;
    auto& oldState=oldRayPolicy["collision_workflow_state"];
    oldState["policy_version"]=2;
    oldState["interval_round"]=10;
    oldState["precision_interval_round"]=10;
    oldState["phase"]="intervals";
    for(const auto* policy : {"percentage_8_stage_then_pool_v9", "percentage_8_stage_then_pool_v10"}) {
        oldState["interval_search_policy"]=policy;
        repairSafe=false;intervalSearches=0;result=run(oldRayPolicy);
        const auto& migrated=saved["collision_workflow_state"];
        require(result.value("success",false) && intervalSearches==1 && migrated["interval_round"]==2 &&
            migrated["precision_interval_round"]==1 && !migrated["search_cache"].contains("obsolete"),
            "A completed old interval schedule retries the corrected search from stage one");
    }
    // Native policy resumes its own interval counter, independently of controls.
    auto resume=input;resume["collision_workflow_state"]={{"policy_version",2},{"control_round",6},{"interval_round",7},{"phase","intervals"}};
    repairSafe=false;progress=J::array();result=run(resume);
    require(result.value("success",false),"Resume completes independently");
    for(const auto& p:progress)if(p.value("stage",std::string())=="interval_repair")require(p.value("interval_repair_round",0)==7,"Resume must not reset interval counter");

    using namespace rws_native_planning::detail;
    const J page={{"point_search_step_angle_deg",3.},{"point_search_roll_step_deg",5.}};
    const double standardFractions[]={0,0,0,.5,.6,.8,.8,.8,.8,.8,.8,.8,1,1,1,1};
    for(int round=1;round<=16;++round) {
        const auto s=standardSinglePointStage(page,round);
        require(s.maxAngleDeg==(round==1?30.:round==2?60.:80.) &&
            s.distanceFraction==standardFractions[round-1],"Standard range schedule");
        require(s.angleStepDeg==(round<=12?3.:round==13?2.:1.) &&
            s.distanceStepMm==(round==4?5.:round<=12?3.:round==13?2.:1.),"Standard direction and distance resolution");
        require(s.rollHalfRangeDeg==(round>=13 && round<=15?45.+10.*(round-12):45.) &&
            s.rollStepDeg==(round<=12?5.:round<=15?3.:2.),"Standard roll schedule");
    }
    const double precisionAngles[]={30,60,80,30,60,80,80,80,80,80};
    const double precisionFractions[]={0,0,0,.2,.4,.6,.8,1,1,1};
    for(int round=1;round<=10;++round) {
        const auto s=precisionSinglePointStage(round);
        require(s.maxAngleDeg==precisionAngles[round-1] && s.distanceFraction==precisionFractions[round-1] &&
            s.angleStepDeg==(round>=6 && round<=8?2.:1.) && s.distanceStepMm==2. &&
            s.rollHalfRangeDeg==80. && s.rollStepDeg==(round>=5 && round<=9?2.:1.),
            "Precision single-point geometry follows all ten stages");
    }
    std::cout<<"Independent rounds, progressive authorization, nine-round cap, migration and resume passed.\n";return 0;
}catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}}
