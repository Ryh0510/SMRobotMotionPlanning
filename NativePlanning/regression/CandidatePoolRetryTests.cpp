#include "NativeCandidatePoolRetry.h"
#include "NativeCollisionWorkflow.h"
#include <iostream>

using J=nlohmann::json;
static void require(bool value,const char* message){if(!value)throw std::runtime_error(message);}
static J metric(int physical,int clearance) {
    return {{"physical_collision_samples",physical},{"clearance_violation_samples",clearance},
        {"unknown_samples",0},{"ik_failed_samples",0}};
}
static J request() {
    J points=J::array();
    for(int i=0;i<4;++i)points.push_back({{"position_m",{i*.1,0.,0.}},
        {"quaternion_xyzw",{0.,0.,0.,1.}},{"time_s",double(i)*2.75},{"collision_control_id",i},
        {"point_type",1},{"cnt",50},{"source",{{"speed_mm_s",500.}}},
        {"spray",{{"target_mm",{i*100.,0.,50.}},{"axis_tool",{0.,0.,1.}},{"distance_mm",50.}}}});
    J poses=J::array();
    poses.push_back({{"point",points[1]},{"state","unknown"},{"configurations",J::array()}});
    for(double y:{.01,.02}) {
        J p=points[1];p["position_m"][1]=y;
        poses.push_back({{"point",p},{"state","safe"},
            {"configurations",J::array({{{"valid",true},{"ik_valid",true},{"min_distance_m",.01}}})}});
    }
    return {{"points",points},{"minimum_clearance_enabled",true},{"minimum_clearance_m",.005},
        {"candidate_pool_retry_sweeps",2},{"candidate_layers",J::array({{{"control_id",1},{"poses",poses}}})}};
}
int main() {
    try {
        {
            auto input=request();
            J pools=J::object();
            for(int endpoint:{1,2}) {
                auto& choices=pools[std::to_string(endpoint)]=J::array();
                for(int rank=1;rank<=50;++rank) {
                    auto point=input["points"][endpoint];
                    point["position_m"][1]=rank*.0001;
                    choices.push_back({{"point",point},{"state","safe"},{"configurations",J::array({
                        {{"valid",true},{"ik_valid",true},{"min_distance_m",.0001}}})}});
                }
            }
            int validations=0;
            auto eval=[&](const J& q){
                ++validations;
                require(q.value("cnt_v2_final_review",false) && !q.value("minimum_clearance_enabled",true),
                    "Final pair trials must use collision-only CNTv2");
                const auto& points=q.at("points");
                if(q.value("candidate_pool_retry_trial_batch",false)) {
                    require(q.at("interval_trial_starts").size()==2500,"Expected 2500 trials plus the baseline");
                    require(points.size()==2501*4,"Every pair must get a complete trial window");
                }
                J metrics=J::array(), ranges=J::array();
                int collisions=0;
                for(std::size_t e=0;e+1<points.size();++e) {
                    const bool bad=points[e]["collision_control_id"]==1 &&
                        (points[e]["position_m"][1]!=.005 || points[e+1]["position_m"][1]!=.005);
                    metrics.push_back(metric(bad,0));
                    if(bad){++collisions;ranges.push_back({{"edge_index",e}});}
                }
                return J{{"physical_collision_samples",collisions},{"edge_safety_metrics",metrics},
                    {"collision_ranges",ranges},{"unknown_samples",0},{"ik_failed_samples",0}};
            };
            auto initial=J{{"physical_collision_samples",1},{"collision_intervals",1},{"edge_safety_metrics",J::array({metric(0,0),metric(1,0),metric(0,0)})},
                {"collision_ranges",J::array({{{"edge_index",1}}})}};
            std::vector<std::string> phases;
            auto result=rws_native_planning::detail::retryCntEndpointPairs(input,pools,std::move(initial),eval,
                [&](const J& trial,int remaining){
                    require(trial.at("combinations")==2500 && trial.at("edge_index")==1 && remaining==1,"Missing pair repair progress");
                    phases.push_back(trial.at("phase").get<std::string>());
                },{});
            require(phases==std::vector<std::string>{"local_batch","full_path"},"Local pair search and full-path checks need separate progress");
            require(validations==2 && result["physical_collision_samples"]==0,"The last pair must pass full-path review");
            require(input["points"][1]["position_m"][1]==.005 && input["points"][2]["position_m"][1]==.005,
                "Both endpoints of the successful pair must be applied");
        }
        for(int scenario=0;scenario<3;++scenario) {
            auto input=request();
            const auto evaluate=[&](const J& q) {
                const auto& p=q.at("points");J metrics=J::array();
                for(std::size_t e=0;e+1<p.size();++e) {
                    const auto y=std::max(p[e]["position_m"][1].get<double>(),p[e+1]["position_m"][1].get<double>());
                    const int x=int(std::llround(p[e]["position_m"][0].get<double>()*10));
                    if(x>=2){metrics.push_back(metric(0,0));continue;}
                    if(scenario==0)metrics.push_back(y>.015?metric(0,0):metric(1,y>0?11:9));
                    if(scenario==1)metrics.push_back(x==0?(y>0?metric(0,1):metric(0,0)):(y>0?metric(0,0):metric(0,20)));
                    if(scenario==2)metrics.push_back(y>0?metric(1,0):metric(0,10));
                }
                int physical=0,clearance=0,bad=0;
                for(const auto& m:metrics){physical+=m["physical_collision_samples"].get<int>();clearance+=m["clearance_violation_samples"].get<int>();bad+=(m["physical_collision_samples"].get<int>()+m["clearance_violation_samples"].get<int>())>0;}
                return J{{"success",bad==0},{"physical_collision_samples",physical},{"clearance_violation_samples",clearance},
                    {"collision_samples",physical+clearance},{"collision_intervals",bad},{"unknown_intervals",0},{"unknown_samples",0},{"ik_failed_samples",0},
                    {"native_gpu_ik_enabled",true},{"edge_safety_metrics",metrics},
                    {"acceleration",{{"gpu_calls",1},{"gpu_seeds",100},{"gpu_max_batch",100},{"openmp_workers",2}}}};
            };
            auto result=retryNativeCandidatePools(input,evaluate);
            const auto& out=result["repaired_request"]["points"];
            if(scenario==0) {
                require(result["changes"].size()==1,"Did not adopt lower-ranked path-safe candidate");
                require(out[1]["position_m"][1]==.02,"Selected point score winner instead of path-safe candidate");
                require(result["final"]["collision_samples"]==0,"Repair did not clear neighboring edges");
            } else require(result["changes"].empty(),"Accepted safe-edge or physical-collision regression");
            for(std::size_t i=0;i<out.size();++i) {
                require(out[i]["source"]==input["points"][i]["source"],"Changed speed metadata");
                require(out[i]["cnt"]==50,"Changed CNT");
                require(out[i]["time_s"]==input["points"][i]["time_s"],"Changed original time");
                require(out[i]["spray"]["target_mm"]==input["points"][i]["spray"]["target_mm"],"Changed target");
            }
            if(scenario==0) {
                auto production=input;
                production["interval_repair_rounds"]=9;
                production["collision_workflow_state"]={{"policy_version",2},{"control_round",6},{"interval_round",1},
                    {"phase","intervals"},{"pose_pool_storage","candidate_layers"},{"interval_search_policy",rws_native_planning::detail::intervalSearchPolicy}};
                std::set<int> sphericalStages;int trialBatches=0,activeRound=0;
                const auto native=[&](const J& q)->J {
                    if(q.value("native_interval_scan",false)) {
                        if(q.value("candidate_pool_retry_trial_batch",false)) {
                            ++trialBatches;require(activeRound==9,"Candidate retry ran before the ninth round");
                            require(q["interval_trial_starts"]==J::array({3}) && q["points"].size()==6,"Two disjoint three-point trials expected");
                        } else require(!q.contains("interval_trial_starts"),"Full review must not skip any edges");
                        auto r=evaluate(q);J ranges=J::array();
                        for(std::size_t e=0;e<r["edge_safety_metrics"].size();++e)if(r["edge_safety_metrics"][e]["physical_collision_samples"].get<int>()+r["edge_safety_metrics"][e]["clearance_violation_samples"].get<int>()>0)
                            ranges.push_back({{"edge_index",e},{"start_sample",1},{"end_sample",1}});
                        r["unresolved_ranges"]=ranges;return r;
                    }
                    if(q.value("single_point_coverage",false)) {
                        sphericalStages.insert(q.at("interval_search_stage").get<int>());
                        return {{"success",false},{"candidate_layers",J::array()}};
                    }
                    J layers=J::array();
                    for(std::size_t i=0;i<q["points"].size();++i)layers.push_back({{"point_index",i},{"ik_valid_candidates",1},
                        {"candidates",J::array({{{"valid",true},{"ik_valid",true},{"rejection",""},{"min_distance_m",.01},
                            {"native_fk_tcp_pose",{{"position_m",q["points"][i]["position_m"]},{"quaternion_xyzw",q["points"][i]["quaternion_xyzw"]}}}}})}});
                    return {{"success",true},{"candidate_layers",layers}};
                };
                auto repaired=runNativeCollisionWorkflow(production,native,[&](const std::string& event){
                    activeRound=J::parse(event).value("interval_repair_round",0);},[](const J&){},{});
                require(trialBatches==1 && sphericalStages==std::set<int>({1,2,3,4,5,6,7,8}),"Only the first eight rounds may search spherical candidates");
                require(repaired.value("success",false) && repaired.value("final_review_passed",false),"Pool adoption still requires independent final review");
                require(repaired["repaired_request"]["points"][1]["position_m"][1]==.02,"Production did not retain path-safe alternative");
            }
        }
        std::cout<<"Candidate pool retry selection and regression guards passed\n";
        return 0;
    } catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}
}
