#pragma once
#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <utility>
#include <nlohmann/json.hpp>

namespace rws_native_planning::detail {
constexpr int intervalSphericalSearchRounds=8;
constexpr int intervalCandidatePoolRound=intervalSphericalSearchRounds+1;
constexpr int maximumIntervalRepairRounds=intervalCandidatePoolRound;
constexpr const char* intervalSearchPolicy="percentage_8_stage_then_pool_v11";
constexpr const char* precisionIntervalSearchPolicy="precision_8_stage_then_pool_v1";
struct SphericalSearchStage {
    int index;
    double maxAngleDeg,angleStepDeg,distanceFraction,distanceStepMm,rollHalfRangeDeg,rollStepDeg;
    const char* name;
};
inline SphericalSearchStage intervalSearchStage(int round, bool precision=false){
    static constexpr SphericalSearchStage stages[]={
        {1,30.,2.,.40,4.,10.,2.,"local"},
        {2,80.,5.,.20,5.,30.,3.,"quick"},
        {3,80.,5.,.40,5.,65.,5.,"expand"},
        {4,80.,5.,.50,5.,65.,5.,"expand_more"},
        {5,80.,3.,.80,3.,65.,5.,"dense"},
        {6,80.,3.,1.,3.,65.,3.,"full"},
        {7,80.,2.,1.,3.,80.,2.,"refine"},
        {8,80.,5.,1.,5.,85.,5.,"final"}
    };
    static constexpr SphericalSearchStage precisionStages[]={
        {1,30.,1.,.20,2.,10.,1.,"local"},
        {2,80.,3.,.40,2.,30.,2.,"expand"},
        {3,80.,3.,.60,2.,65.,2.,"expand_more"},
        {4,80.,2.,.80,2.,65.,2.,"dense"},
        {5,80.,2.,1.,2.,85.,2.,"full"},
        {6,60.,1.,.80,2.,65.,1.,"refine"},
        {7,80.,1.,1.,2.,85.,2.,"fine"},
        {8,80.,1.,1.,2.,85.,1.,"final"}
    };
    const auto index=std::clamp(round,1,intervalSphericalSearchRounds)-1;
    return precision?precisionStages[index]:stages[index];
}
inline int intervalRepairBudget(int requested){
    if(requested<1 || requested>1000)throw std::runtime_error("interval_repair_rounds must be in [1,1000]");
    return std::min(maximumIntervalRepairRounds,requested);
}
inline double intervalDistanceAdjustment(int round,double authorizedMm,bool precision=false){
    if(!std::isfinite(authorizedMm) || authorizedMm<0)throw std::runtime_error("Invalid authorized spray distance range");
    const auto stage=intervalSearchStage(round,precision);
    return authorizedMm*stage.distanceFraction;
}
inline std::pair<double,double> intervalDistanceBounds(double sourceMm,double authorizedMm,int round){
    const double adjustment=intervalDistanceAdjustment(round,authorizedMm);
    // Spray distance is signed. Preserve the full authorized interval,
    // including negative values and ranges that cross zero.
    return {(sourceMm-adjustment)*.001,(sourceMm+adjustment)*.001};
}
inline void applySphericalSearchStage(nlohmann::json& q,const SphericalSearchStage& s){
    q["point_search_max_angle_deg"]=s.maxAngleDeg;
    q["point_search_step_angle_deg"]=s.angleStepDeg;
    q["point_search_step_distance_mm"]=s.distanceStepMm;
    q["point_search_roll_half_range_deg"]=s.rollHalfRangeDeg;
    q["point_search_roll_step_deg"]=s.rollStepDeg;
}
inline void applyIntervalSearchStage(nlohmann::json& q,int round,double /*authorizedMm*/,bool precision=false){
    const auto s=intervalSearchStage(round,precision);
    applySphericalSearchStage(q,s);
    q["interval_search_policy"]=precision?precisionIntervalSearchPolicy:intervalSearchPolicy;
    q["interval_search_stage"]=s.index;
    q["streaming_point_coverage"]=false;
}
inline nlohmann::json sphericalSearchTelemetry(const SphericalSearchStage& s,double authorizedMm,
    const char* policy,int stageCount){
    const double adjustment=authorizedMm*s.distanceFraction;
    return {{"policy",policy},{"stage",s.index},{"stage_count",stageCount},{"stage_name",s.name},
        {"max_angle_deg",s.maxAngleDeg},{"angle_step_deg",s.angleStepDeg},{"distance_step_mm",s.distanceStepMm},
        {"distance_adjustment_mm",adjustment},
        {"distance_adjustment_percent",s.distanceFraction*100.},{"requested_distance_adjustment_mm",adjustment},{"authorized_distance_adjustment_mm",authorizedMm},
        {"minimum_distance_adjustment_mm",0.},
        {"roll_half_range_deg",s.rollHalfRangeDeg},{"roll_step_deg",s.rollStepDeg}};
}
inline nlohmann::json intervalSearchTelemetry(int round,double authorizedMm,bool precision=false){
    const auto* policy=precision?precisionIntervalSearchPolicy:intervalSearchPolicy;
    if(round==intervalCandidatePoolRound)return {{"policy",policy},{"stage",round},
        {"stage_count",maximumIntervalRepairRounds},{"stage_name","saved_candidate_retry"}};
    return sphericalSearchTelemetry(intervalSearchStage(round,precision),authorizedMm,policy,maximumIntervalRepairRounds);
}
}
