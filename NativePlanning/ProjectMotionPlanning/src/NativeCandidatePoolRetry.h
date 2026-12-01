#pragma once
#include "CandidatePosePool.h"
#include "CollisionWorkflowPayload.h"
#include <chrono>
#include <functional>
#include <map>
#include <set>
#include <tuple>

// Shared production/headless retry. Reuses archived poses only; performs no spherical
// search and never changes the speed, CNT, targets, point order or IK solver.
template<class Evaluate>
nlohmann::json retryNativeCandidatePools(nlohmann::json input, Evaluate&& evaluate,
    const nlohmann::json* savedPools=nullptr, const nlohmann::json* initialReport=nullptr,
    std::function<bool()> cancelled={}, std::function<void(const nlohmann::json&)> progress={},
    bool collisionEdgesOnly=false)
{
    using J=nlohmann::json;
    const auto started=std::chrono::steady_clock::now();
    const int sweeps=input.value("candidate_pool_retry_sweeps",2);
    if(sweeps<1 || sweeps>10)throw std::runtime_error("Candidate pool retry sweeps must be in [1,10]");
    J localPools=J::object();
    if(!savedPools)for(auto& layer:input.at("candidate_layers"))localPools[layer.at("control_id").dump()]=std::move(layer.at("poses"));
    const J& pools=savedPools?*savedPools:localPools;
    input.erase("candidate_layers");input.erase("collision_workflow_state");
    const auto stopped=[&](){return cancelled && cancelled();};
    const auto emit=[&](const J& event){if(progress)progress(event);};
    J request=rws_native_planning::detail::collisionWorkflowComputeRequest(input);
    for(const auto* key:{"collision_workflow","one_click_optimization","repair_collision_intervals","candidate_pool_retry_experiment","candidate_pool_retry_sweeps","required_fanuc_configuration"})request.erase(key);
    request.erase("interval_trial_starts");request.erase("candidate_pool_retry_trial_batch");
    request["native_gpu_ik"]=true;request["ignore_joint_limits"]=true;
    request["native_interval_scan"]=true;request["interval_spacing_m"]=.001;
    request["derive_interpolated_spray_targets"]=true;
    request["single_point_coverage"]=false;request["streaming_point_coverage"]=false;
    request["collision_endpoint_coverage"]=false;request["collision_endpoint_coverage_only"]=false;
    request["control_points_only"]=true;request["independent_points_only"]=true;
    request["sparse_collision_only"]=true;request["return_candidates"]=true;
    request["optimize_avoidance"]=false;request["point_search_attempts"]=0;
    request["ik_cached_candidates_only"]=false;
    request["turn_segment_starts"]=J::array();
    for(std::size_t i=0;i<request["points"].size();++i)request["points"][i]["time_s"]=double(i);
    J execution={{"gpu_calls",0ULL},{"gpu_seeds",0ULL},{"gpu_max_batch",0ULL},{"openmp_workers",0ULL},
        {"gpu_ik_seconds",0.},{"openmp_collision_seconds",0.}};
    const auto run=[&](const J& q) {
        auto scan=q;
        // Match the production workflow's independent dense scan: interior
        // samples derive targets and do not inherit transition-only boxes.
        for(auto& p:scan["points"])p["point_type"]=1;
        auto r=evaluate(scan);
        r.erase("joint_samples");
        if(r.contains("error") || r.value("cancelled",false))throw std::runtime_error("Pool retry native validation failed: "+r.dump());
        const auto a=r.value("acceleration",J::object());
        if(!r.value("native_gpu_ik_enabled",false) || a.value("gpu_calls",0ULL)==0 || a.value("openmp_workers",0ULL)==0)
            throw std::runtime_error("Pool retry requires actual CUDA IK and isolated-scene OpenMP BVH");
        for(const auto* k:{"gpu_calls","gpu_seeds"})execution[k]=execution[k].template get<unsigned long long>()+a.value(k,0ULL);
        for(const auto* k:{"gpu_max_batch","openmp_workers"})execution[k]=std::max(execution[k].template get<unsigned long long>(),a.value(k,0ULL));
        const auto t=r.value("timing",J::object());
        for(const auto* k:{"gpu_ik_seconds","openmp_collision_seconds"})execution[k]=execution[k].template get<double>()+t.value(k,0.);
        if(!r.contains("edge_safety_metrics") || r["edge_safety_metrics"].size()+1!=q["points"].size())
            throw std::runtime_error("Pool retry missing per-edge validation evidence");
        return r;
    };
    const auto small=[](const J& r) {
        J s;
        for(const auto* k:{"success","collision_intervals","collision_samples","physical_collision_samples","clearance_violation_samples","ik_failed_samples","unknown_intervals","unknown_samples","dense_points","acceleration","timing"})
            if(r.contains(k))s[k]=r[k];
        return s;
    };
    struct Counts {long long physical=0,total=0,unknown=0;};
    const auto count=[](const J& m) {
        Counts c;c.physical=m.value("physical_collision_samples",0LL);
        c.unknown=m.value("unknown_samples",0LL)+m.value("ik_failed_samples",0LL);
        c.total=c.physical+m.value("clearance_violation_samples",0LL)+c.unknown;return c;
    };
    const auto add=[](Counts a,Counts b){return Counts{a.physical+b.physical,a.total+b.total,a.unknown+b.unknown};};
    auto current=initialReport?*initialReport:run(request);const J baseline=small(current);
    J history=J::array(),changes=J::array();
    const auto position=rws_native_planning::detail::poolPosition;
    const auto rotation=rws_native_planning::detail::poolRotation;
    const double minimum=request.value("minimum_clearance_enabled",false)?request.value("minimum_clearance_m",0.):0.;
    for(int sweep=1;sweep<=sweeps && !stopped();++sweep) {
        std::set<std::size_t> centers;
        const auto& metrics=current.at("edge_safety_metrics");
        for(std::size_t e=0;e<metrics.size();++e) {
            const auto measured=count(metrics[e]);
            if((collisionEdgesOnly?measured.total-measured.unknown:measured.total)>0) {
                centers.insert(e);centers.insert(e+1);
            }
        }
        if(centers.empty())break;
        struct Trial {std::size_t index,rank,first,edges;J point;Counts old;};
        std::vector<Trial> trials;
        J batch=request;batch["points"]=J::array();batch["interval_trial_starts"]=J::array();
        for(auto i:centers) {
            const auto& p=request["points"][i];const auto found=pools.find(p.at("collision_control_id").dump());
            if(found==pools.end())continue;
            const auto first=i?i-1:i,last=std::min(i+1,request["points"].size()-1);
            Counts old;for(auto e=first;e<last;++e)old=add(old,count(metrics[e]));
            std::size_t rank=0;
            for(const auto& entry:found.value()) {
                const auto candidateRank=rank++;
                if(entry.value("state",std::string())!="safe")continue;
                const auto& candidate=entry.at("point");
                if((position(candidate)-position(p)).norm()<1e-7 && rotation(candidate).angularDistance(rotation(p))<1e-7)continue;
                if(!candidate.contains("spray") || candidate["spray"]["target_mm"]!=p["spray"]["target_mm"])continue;
                bool certified=false;
                for(const auto& c:entry.at("configurations"))if(c.value("valid",false) && c.value("ik_valid",false) &&
                    c.contains("min_distance_m") && c["min_distance_m"].is_number() && c["min_distance_m"].template get<double>()>minimum)certified=true;
                if(!certified)continue;
                auto selected=p;selected["position_m"]=candidate["position_m"];selected["quaternion_xyzw"]=candidate["quaternion_xyzw"];
                selected["spray"]["distance_mm"]=candidate["spray"]["distance_mm"];selected.erase("robot_solution");
                selected["collision_clearance_qualified"]=true;selected["collision_clearance_status"]="qualified";
                if(entry.contains("ranking")) {
                    selected["collision_selection"]=entry["ranking"];
                    selected["collision_search_clearance_m"]=entry["ranking"]["clearance_m"];
                }
                const auto offset=batch["points"].size();
                if(offset)batch["interval_trial_starts"].push_back(offset);
                for(auto j=first;j<=last;++j) {
                    auto point=j==i?selected:request["points"][j];point["time_s"]=double(batch["points"].size());
                    batch["points"].push_back(std::move(point));
                }
                trials.push_back({i,candidateRank,offset,last-first,std::move(selected),old});
            }
        }
        J round={{"sweep",sweep},{"problem_endpoints",centers.size()},{"trials",trials.size()},{"before",small(current)}};
        if(trials.empty()){round["stop_reason"]="no_alternative_saved_safe_poses";history.push_back(round);break;}
        emit({{"type","candidate_pool_retry_progress"},{"sweep",sweep},{"phase","candidate_validation"},{"trials",trials.size()},{"problem_endpoints",centers.size()}});
        // Keep all trials in one native batch, with explicit disjoint path boundaries.
        batch["candidate_pool_retry_trial_batch"]=true;
        const auto tested=run(batch);const auto& tm=tested.at("edge_safety_metrics");
        round["batch_validation"]=small(tested);round["batch_validation"]["synthetic_connectors_not_real_trajectory"]=true;
        for(const auto* key:{"trial_connector_count","skipped_trial_connector_samples"})
            if(tested.contains(key))round["batch_validation"][key]=tested.at(key);
        std::map<std::size_t,std::pair<std::size_t,Counts>> best;
        J details=J::array();
        for(std::size_t k=0;k<trials.size();++k) {
            const auto& t=trials[k];Counts value;bool regressedSafe=false;std::size_t bad=0;
            const auto realFirst=t.index?t.index-1:0;
            for(std::size_t e=0;e<t.edges;++e) {
                const auto c=count(tm[t.first+e]);value=add(value,c);bad+=c.total>0;
                if(count(metrics[realFirst+e]).total==0 && c.total>0)regressedSafe=true;
            }
            const bool accepted=!regressedSafe && value.unknown==0 && value.physical<=t.old.physical && value.total<t.old.total;
            if(input.value("candidate_pool_retry_record_trials",true))details.push_back({{"point_index",t.index},{"pool_rank",t.rank},{"physical",value.physical},{"bad_samples",value.total},
                {"bad_neighbor_edges",bad},{"improves_without_collision_regression",accepted}});
            if(!accepted)continue;
            const auto it=best.find(t.index);
            if(it==best.end() || std::make_tuple(value.total,value.physical,t.rank)<
                std::make_tuple(it->second.second.total,it->second.second.physical,trials[it->second.first].rank))best[t.index]={k,value};
        }
        round["trial_results"]=std::move(details);round["improvable_endpoints"]=best.size();
        // Greedy independent set: selected centers have disjoint neighbor edges.
        std::vector<std::size_t> order;for(const auto& b:best)order.push_back(b.second.first);
        std::stable_sort(order.begin(),order.end(),[&](auto a,auto b){return trials[a].old.total-best.at(trials[a].index).second.total>
            trials[b].old.total-best.at(trials[b].index).second.total;});
        J beforePoints=request["points"],applied=J::array();std::set<std::size_t> occupied;
        for(auto k:order) {
            const auto& t=trials[k];const auto first=t.index?t.index-1:0;
            bool conflict=false;for(std::size_t e=0;e<t.edges;++e)conflict=conflict || occupied.count(first+e)>0;
            if(conflict)continue;
            request["points"][t.index]=t.point;
            for(std::size_t e=0;e<t.edges;++e)occupied.insert(first+e);
            applied.push_back({{"sweep",sweep},{"point_index",t.index},{"control_id",t.point["collision_control_id"]},{"pool_rank",t.rank},
                {"local_bad_samples_before",t.old.total},{"local_bad_samples_after",best.at(t.index).second.total}});
        }
        round["applied_count"]=applied.size();
        if(applied.empty()){round["stop_reason"]="no_single_point_alternative_improves_path";history.push_back(round);break;}
        emit({{"type","candidate_pool_retry_progress"},{"sweep",sweep},{"phase","full_path_validation"},{"applied_count",applied.size()}});
        auto verified=run(request);
        bool newUnsafe=false;for(std::size_t e=0;e<metrics.size();++e)if(count(metrics[e]).total==0 && count(verified["edge_safety_metrics"][e]).total>0)newUnsafe=true;
        if(newUnsafe || verified.value("physical_collision_samples",0LL)>current.value("physical_collision_samples",0LL) ||
            verified.value("collision_samples",0LL)>=current.value("collision_samples",0LL) ||
            verified.value("unknown_intervals",0)>0 || verified.value("ik_failed_samples",0)>0) {
            request["points"]=std::move(beforePoints);round["rolled_back"]=true;round["rejected_full_scan"]=small(verified);history.push_back(round);break;
        }
        current=std::move(verified);round["after"]=small(current);history.push_back(round);
        for(auto& row:applied)changes.push_back(std::move(row));
        emit({{"type","candidate_pool_retry_progress"},{"sweep",sweep},{"phase","verified"},{"applied_count",applied.size()},
            {"collision_intervals",current.value("collision_intervals",0)},{"collision_samples",current.value("collision_samples",0)},
            {"physical_collision_samples",current.value("physical_collision_samples",0)}});
    }
    auto final=(!initialReport && !stopped())?run(request):std::move(current);
    // Dense validation uses synthetic monotonic times; the returned control
    // trajectory keeps the caller's original timing metadata.
    for(std::size_t i=0;i<request["points"].size();++i) {
        if(input["points"][i].contains("time_s"))request["points"][i]["time_s"]=input["points"][i]["time_s"];
        else request["points"][i].erase("time_s");
    }
    J report={{"candidate_pool_retry_experiment",true},{"success",final.value("success",false)},
        {"outcome",final.value("success",false)?"qualified":"best_available"},{"baseline",baseline},{"final",small(final)},
        {"history",history},{"changes",changes},{"workflow_execution",execution},{"repaired_request",request},
        {"final_validation",final},{"cancelled",stopped()},{"new_spherical_searches",0},{"speed_and_cnt_preserved",true},
        {"elapsed_seconds",std::chrono::duration<double>(std::chrono::steady_clock::now()-started).count()}};
    return report;
}
