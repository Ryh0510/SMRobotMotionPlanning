#include "NativeCollisionWorkflow.h"
#include <iostream>
using J=nlohmann::json;
static void require(bool ok,const char* text){if(!ok)throw std::runtime_error(text);}
static J input() {
    J q={{"minimum_clearance_enabled",true},{"minimum_clearance_m",.005},
        {"spray_distance_adjustment_range_mm",100.},{"interval_repair_rounds",2},{"point_search_rounds",2},{"points",J::array()}};
    for(int i=0;i<2;++i)q["points"].push_back({{"position_m",{.01*i,0.,0.}},
        {"quaternion_xyzw",{0.,0.,0.,1.}},{"time_s",double(i)},{"point_type",1},
        {"spray",{{"target_mm",{10.*i,0.,60.}},{"axis_tool",{0.,0.,1.}},{"distance_mm",60.},{"source_distance_mm",60.}}}});
    return q;
}
static J layers(const J& q,double gap,bool search,bool ik=true) {
    J rows=J::array();
    for(std::size_t i=0;i<q["points"].size();++i) {
        auto pose=J{{"position_m",q["points"][i]["position_m"]},{"quaternion_xyzw",q["points"][i]["quaternion_xyzw"]}};
        if(search)pose["position_m"][1]=gap;
        rows.push_back({{"point_index",i},{"ik_valid_candidates",ik?1:0},{"candidates",J::array({{
            {"valid",ik && gap>.005},{"ik_valid",ik},{"rejection",gap>.005?"":"clearance_violation"},
            {"min_distance_m",gap},{"native_fk_tcp_pose",pose}}})}});
    }
    return {{"success",ik && gap>.005},{"candidate_layers",rows}};
}
static J scan(bool safe,int samples=1) {
    return {{"success",safe},{"collision_intervals",safe?0:1},{"collision_samples",safe?0:samples},
        {"safe_intervals",safe?1:0},{"unknown_samples",0},{"ik_failed_samples",0},
        {"collision_ranges",safe?J::array():J::array({{{"edge_index",0},{"start_sample",2},{"end_sample",2}}})}};
}
int main(){try {
    auto q=input();J saved,progress=J::array();int searches=0;bool improved=false;
    auto save=[&](const J& v){saved=v;};auto publish=[&](const std::string& v){progress.push_back(J::parse(v));};
    auto result=runNativeCollisionWorkflow(q,[&](const J& r)->J {
        const bool final=r.value("cnt_v2_final_review",false);
        require(r.value("minimum_clearance_enabled",false)==!final && r.at("minimum_clearance_m")== (final?0.:.005),
            "Page clearance applies before the collision-only CNTv2 review");
        require(r.value("retain_clearance_fallback",false),"Measured fallback mode missing");
        if(r.value("native_interval_scan",false))return scan(improved);
        if(r.value("single_point_coverage",false)) {
            require(!r.value("collision_endpoint_coverage_only",false),"Unqualified controls should continue their own rounds");
            ++searches;
            if(searches==2)require(saved["points"][0]["position_m"][1]==.004 && saved["points"][0]["collision_clearance_qualified"]==false,"Fallback must become ordinary persisted point");
            improved=searches==2;return layers(r,improved?.006:.004,true);
        }
        return layers(r,improved?.006:.003,false);
    },publish,save,{});
    require(result.value("success",false) && searches==2,"Fallback controls were completed early or discarded");
    bool unfinished=false;for(const auto& p:progress)if(p.value("clearance_insufficient_controls",0)==2) {
        require(p.value("controls_done",-1)==0,"Insufficient clearance counted complete");unfinished=true;
    }
    require(unfinished,"Missing insufficient-clearance progress");
    // Interval fallback is eligible after round six and must be measured by
    // the dense scan before final qualification or the next round.
    for(const bool finalPass:{false,true}) {
        q=input();q["point_search_rounds"]=1;q["interval_repair_rounds"]=finalPass?8:7;
        q["collision_workflow_state"]={{"policy_version",2},{"control_round",2},{"interval_round",7},{"phase","intervals"}};
        int scans=0,intervalSearches=0;bool fallbackScanned=false;J checkpointAfterFallback;progress=J::array();
        result=runNativeCollisionWorkflow(q,[&](const J& r)->J {
            if(r.value("native_interval_scan",false)) {
                ++scans;
                const bool final=r.value("cnt_v2_final_review",false);
                require(!r.contains("clearance_fallback_floor_m") && r.at("minimum_clearance_m")== (final?0.:.005),
                    "Only the final CNTv2 scan drops the clearance threshold");
                if(intervalSearches==1) {
                    require(r["points"][0]["position_m"][1]==.004,"Fallback rolled back before next round");
                    fallbackScanned=true;
                }
                return scan(intervalSearches>=2);
            }
            if(r.value("single_point_coverage",false)) {
                if(r["points"][0].contains("collision_parent_edge"))return {{"candidate_layers",J::array()}};
                ++intervalSearches;
                require(scans>0,"Interval candidates must come from measured ranges");
                if(intervalSearches==2) {
                    require(fallbackScanned && r["points"][0]["collision_search_clearance_m"]==.004,"Later round did not optimize the measured fallback point");
                    require(r["points"][0]["spray"]["target_mm"]==q["points"][0]["spray"]["target_mm"],"Fixed target changed");
                    require(r["point_search_maximum_clearances_m"][0]==1e100,"Legacy candidate bands still active");
                }
                return layers(r,intervalSearches==1?.004:.006,true);
            }
            return layers(r,.006,false);
        },publish,[&](const J& v){saved=v;if(v["points"][0].value("collision_clearance_status",std::string())=="clearance_insufficient")checkpointAfterFallback=v;},{});
        require(fallbackScanned && !checkpointAfterFallback.is_null(),"Fallback was not measured and checkpointed");
        const int completed=finalPass?8:7;
        require(saved["collision_workflow_state"]["interval_rounds_completed"]==completed,"Completed fallback round missing from checkpoint");
        int observed=0;double fraction=0.;
        for(const auto& event:progress) {
            const int done=event.value("interval_rounds_completed",0);
            require(done>=observed,"Completed round count moved backwards");
            require(event.value("repair_fraction",0.)>=fraction,"Round work progress moved backwards");
            observed=done;fraction=event.value("repair_fraction",0.);
        }
        require(observed==completed && fraction==1.,"Budget-ending fallback did not publish full round work");

        if(finalPass)require(result.value("success",false) && intervalSearches==2,"Later round failed to qualify");
        else {
            require(scans>=2 && intervalSearches==1,"Budget-ending fallback missed dense review");
            require(!result.value("success",true) && result.at("outcome")=="best_available","Fallback certified or reported as failure");
            require(!result.value("validation_pending",false) && result["repaired_request"]["points"][0]["position_m"][1]==.004,"Export lost the measured fallback");
        }
    }
    // Inserted fallback anchors must preserve unresolved neighboring edge identities,
    // including a different interval for which this batch found no usable anchor.
    q=input();q["interval_repair_rounds"]=7;
    q["collision_workflow_state"]={{"policy_version",2},{"interval_round",7},{"phase","intervals"}};
    for(int i=2;i<4;++i){auto p=q["points"][0];p["position_m"][0]=.01*i;p["time_s"]=double(i);p["spray"]["target_mm"][0]=10.*i;q["points"].push_back(p);}
    int anchorScans=0,anchorSearches=0;
    result=runNativeCollisionWorkflow(q,[&](const J& r)->J {
        if(r.value("native_interval_scan",false)) {
            ++anchorScans;
            const bool inserted=r["points"].size()==5;
            auto out=scan(false,inserted?2:3);
            out["collision_intervals"]=2;
            out["collision_ranges"].push_back({{"edge_index",inserted?3:2},{"start_sample",2},{"end_sample",2}});
            return out;
        }
        if(!r.value("single_point_coverage",false))return layers(r,.006,false);
        ++anchorSearches;
        if(anchorSearches==1)return layers(r,.006,true);
        auto out=layers(r,.004,true);
        require(out["candidate_layers"].size()==2,"Representative anchor count changed");
        out["candidate_layers"][1]["candidates"][0]["ik_valid"]=false;
        return out;
    },publish,save,{});
    require(anchorScans>=3 && anchorSearches==2,"Fallback anchor missed independent interpolation");
    require(result["repaired_request"]["points"].size()==5 && !result.value("validation_pending",false),"Measured fallback anchor was lost");
    std::set<std::size_t> pending;
    for(const auto& range:result["collision_ranges"])pending.insert(range["edge_index"].get<std::size_t>());
    require(pending==std::set<std::size_t>({0,3}),"Fallback insertion dropped or misindexed an unresolved interval");
    // Strict equality is unfinished, and an invalid IK cannot become a fallback.
    for(bool ik:{true,false}) {
        q=input();q["interval_repair_rounds"]=1;q["point_search_rounds"]=1;
        result=runNativeCollisionWorkflow(q,[&](const J& r)->J {
            if(r.value("native_interval_scan",false))return scan(false);
            return layers(r,r.value("single_point_coverage",false)?.005:.003,r.value("single_point_coverage",false),ik);
        },publish,save,{});
        require(!result.value("success",true),"Equal threshold or invalid IK certified");
        if(!ik)require(result["repaired_request"]["points"][0]["position_m"][1]==0.,"Invalid IK used as fallback");
    }
    q=input();q["interval_repair_rounds"]=7;
    q["collision_workflow_state"]={{"policy_version",2},{"control_round",3},{"interval_round",5},{"phase","intervals"}};
    progress=J::array();
    result=runNativeCollisionWorkflow(q,[&](const J& r)->J {return r.value("native_interval_scan",false)?scan(false):layers(r,.006,false);},publish,save,[]{return true;});
    require(progress.front()["interval_rounds_completed"]==4,"Resume lost previously completed round work");
    require(std::abs(progress.front()["repair_fraction"].get<double>()-4./7.)<1e-12,"Resume work fraction incorrect");
    require(!rws_native_planning::detail::clearanceOnlyRejection("state_in_collision",.004),"Contact accepted as fallback");
    require(!rws_native_planning::detail::clearanceOnlyRejection("clearance_unavailable",.004),"Unknown accepted as fallback");
    std::cout<<"Clearance fallback, dense interval review, continuation, budget and strict gates passed.\n";return 0;
}catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}}
