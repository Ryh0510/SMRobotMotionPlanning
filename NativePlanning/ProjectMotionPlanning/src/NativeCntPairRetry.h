#pragma once

#include "CandidatePosePool.h"
#include "CollisionWorkflowPayload.h"
#include <functional>
#include <set>

namespace rws_native_planning::detail {

inline void configureCntCollisionReview(PoseJson& request) {
    request["native_interval_scan"]=true;
    request["cnt_v2_final_review"]=true;
    request["minimum_clearance_enabled"]=false;
    request["minimum_clearance_m"]=0.;
}

// Materialize the LS incoming-segment CNT rule before taking trial windows.
inline void applyCntReviewExportSettings(PoseJson& request) {
    const auto options=request.find("ls_export_cnt");
    if(options==request.end())return;
    auto& points=request.at("points");
    std::vector<std::size_t> boundaries;
    for(std::size_t i=0;i<points.size();++i)
        if(points[i].value("point_type",0)==1 && points[i].value("collision_parent_edge",PoseJson()).is_null())
            boundaries.push_back(i);
    const bool startsAtBoundary=!boundaries.empty() && boundaries.front()==0;
    boundaries.push_back(points.size());
    std::size_t first=0;
    for(auto end:boundaries) {
        bool transition=false,middle=false;
        for(auto i=first;i<end;++i) {
            if(!points[i].value("collision_parent_edge",PoseJson()).is_null())continue;
            transition=transition || points[i].value("point_type",0)==2;
            middle=middle || points[i].value("point_type",0)==0;
        }
        const int cnt=options->at(transition && !middle?"transition":"middle").get<int>();
        if(cnt<0 || cnt>100)throw std::runtime_error("Invalid LS CNT export settings");
        for(auto i=first;i<=end && i<points.size();++i) {
            points[i]["cnt"]=cnt;
            points[i]["source"]["termination"]="CNT"+std::to_string(cnt);
        }
        first=end+1;
    }
    if(startsAtBoundary && points.size()>1) {
        points[0]["cnt"]=points[1]["cnt"];
        points[0]["source"]["termination"]=points[1]["source"]["termination"];
    }
}

inline std::vector<PoseJson> cntEndpointChoices(const PoseJson& point,const PoseJson& pools) {
    std::vector<PoseJson> choices;
    const auto pool=pools.find(point.at("collision_control_id").dump());
    if(pool!=pools.end())for(const auto& row:*pool) {
        if(row.value("original",false) || row.value("state",std::string())!="safe")continue;
        const auto& candidate=row.at("point");
        if(point.contains("spray") && (!candidate.contains("spray") ||
            candidate["spray"].at("target_mm")!=point["spray"].at("target_mm")))continue;
        const auto& configs=row.at("configurations");
        if(std::none_of(configs.begin(),configs.end(),[](const auto& c){
            return c.value("valid",false) && c.value("ik_valid",false);
        }))continue;
        auto choice=point;
        choice["position_m"]=candidate.at("position_m");
        choice["quaternion_xyzw"]=candidate.at("quaternion_xyzw");
        if(point.contains("spray"))choice["spray"]["distance_mm"]=candidate["spray"].at("distance_mm");
        choice.erase("robot_solution");
        choices.push_back(std::move(choice));
    }
    return choices;
}

inline double cntArrivalSpeed(const PoseJson& point) {
    const auto source=point.value("source",PoseJson::object());
    return .001*source.value("speed_mm_s",source.value("speed_unit",std::string())=="mm/sec"?
        source.value("speed",0.):0.);
}

std::pair<std::size_t,double> cntReviewFilterContext();

inline std::size_t cntContextTicks(const PoseJson& start,const PoseJson& end,
    std::size_t support,double itpSeconds) {
    const double speed=cntArrivalSpeed(end);
    const double duration=speed>0.?(poolPosition(end)-poolPosition(start)).norm()/speed:
        end.at("time_s").get<double>()-start.at("time_s").get<double>();
    return static_cast<std::size_t>(std::clamp(std::floor(duration/itpSeconds),1.,double(support)));
}

// Include the FIR history and tail around both edited endpoints. Each trial
// has its own filter state. Acceptance always uses the complete program.
inline std::pair<std::size_t,std::size_t> cntPairWindow(const PoseJson& points,std::size_t edge) {
    const auto [support,itpSeconds]=cntReviewFilterContext();
    auto first=edge==0?0:edge-1;
    auto last=std::min(edge+2,points.size()-1);
    for(std::size_t ticks=0;first>0 && ticks<support;--first)
        ticks+=cntContextTicks(points[first-1],points[first],support,itpSeconds);
    for(std::size_t ticks=0;last+1<points.size() && ticks<support;++last)
        ticks+=cntContextTicks(points[last],points[last+1],support,itpSeconds);
    return {first,last};
}

template<class Evaluate,class Progress>
PoseJson retryCntEndpointPairs(PoseJson& request,const PoseJson& pools,PoseJson current,
    Evaluate& evaluate,Progress progress,const std::function<bool()>& cancelled) {
    const auto stopped=[&](){return cancelled && cancelled();};
    const auto physical=[](const PoseJson& metrics){return metrics.value("physical_collision_samples",0LL);};
    const auto unknown=[](const PoseJson& metrics){
        return metrics.value("ik_failed_samples",0LL)+metrics.value("unknown_samples",0LL);
    };
    auto trials=PoseJson::array();
    std::set<std::size_t> edges;
    for(const auto& range:current.at("collision_ranges"))edges.insert(range.at("edge_index").get<std::size_t>());
    for(auto edge:edges) {
        if(stopped() || physical(current)==0)break;
        const auto& before=current.at("edge_safety_metrics");
        if(edge+1>=request.at("points").size() || physical(before.at(edge))==0)continue;
        auto& points=request["points"];
        const auto [first,last]=cntPairWindow(points,edge);
        auto left=cntEndpointChoices(points[edge],pools);
        auto right=cntEndpointChoices(points[edge+1],pools);
        if(left.empty() && right.empty())continue;
        if(left.empty())left.push_back(points[edge]);
        if(right.empty())right.push_back(points[edge+1]);

        auto batch=collisionWorkflowComputeRequest(request,false);
        configureCntCollisionReview(batch);
        batch["candidate_pool_retry_trial_batch"]=true;
        batch["interval_trial_starts"]=PoseJson::array();
        auto& trialPoints=batch["points"]=PoseJson::array();
        const auto append=[&](const PoseJson& a,const PoseJson& b) {
            if(!trialPoints.empty())batch["interval_trial_starts"].push_back(trialPoints.size());
            for(auto i=first;i<=last;++i) {
                trialPoints.push_back(i==edge?a:i==edge+1?b:points[i]);
            }
        };
        append(points[edge],points[edge+1]);
        for(const auto& a:left)for(const auto& b:right)append(a,b);
        const auto combinations=left.size()*right.size();
        PoseJson trial={{"edge_index",edge},{"combinations",combinations},{"phase","local_batch"}};
        progress(trial,current.value("collision_intervals",-1));
        PoseJson checked=evaluate(batch);
        if(checked.contains("error") || checked.value("cancelled",false))return checked;
        if(!checked.contains("edge_safety_metrics") ||
            checked["edge_safety_metrics"].size()+1!=trialPoints.size())
            throw std::runtime_error("CNTv2 pair retry missing per-edge collision evidence");
        const auto& metrics=checked.at("edge_safety_metrics");
        const auto width=last-first+1;
        long long localBefore=0;
        for(std::size_t i=0;i+1<width;++i)localBefore+=physical(metrics[i]);
        std::vector<std::pair<long long,std::size_t>> ranked;
        for(std::size_t pair=0;pair<combinations;++pair) {
            const auto offset=(pair+1)*width;
            long long collisions=0;
            bool usable=true;
            for(std::size_t i=0;i+1<width;++i) {
                const auto& m=metrics[offset+i];
                collisions+=physical(m);
                usable=usable && unknown(m)==0 && (physical(metrics[i])>0 || physical(m)==0);
            }
            if(usable && (collisions<localBefore || collisions==0))ranked.emplace_back(collisions,pair);
        }
        std::sort(ranked.begin(),ranked.end());
        PoseJson summary={{"edge_index",edge},{"left_candidates",left.size()},{"right_candidates",right.size()},
            {"combinations_evaluated",combinations},{"acceleration",checked.value("acceleration",PoseJson::object())},
            {"timing",checked.value("timing",PoseJson::object())},{"accepted",false}};
        // Trial boundaries can change the filter startup. Only the original
        // complete program can confirm that a pair improves the result.
        for(const auto& rankedPair:ranked) {
            if(stopped())break;
            const auto pair=rankedPair.second;
            auto full=collisionWorkflowComputeRequest(request);
            configureCntCollisionReview(full);
            full["points"][edge]=left[pair/right.size()];
            full["points"][edge+1]=right[pair%right.size()];
            trial["phase"]="full_path";
            trial["pair_index"]=pair;
            progress(trial,current.value("collision_intervals",-1));
            PoseJson verified=evaluate(full);
            if(verified.contains("error") || verified.value("cancelled",false))return verified;
            const auto& after=verified.at("edge_safety_metrics");
            bool regressed=false;
            for(std::size_t i=0;i<before.size();++i)
                regressed=regressed || (physical(before[i])==0 && physical(after[i])>0);
            if(unknown(verified)==0 && !regressed && physical(verified)<physical(current)) {
                points[edge]=std::move(left[pair/right.size()]);
                points[edge+1]=std::move(right[pair%right.size()]);
                current=std::move(verified);
                summary["accepted"]=true;
                summary["selected_left_candidate"]=pair/right.size();
                summary["selected_right_candidate"]=pair%right.size();
                break;
            }
        }
        trials.push_back(std::move(summary));
    }
    current["final_candidate_retry"]=std::move(trials);
    return current;
}
}
