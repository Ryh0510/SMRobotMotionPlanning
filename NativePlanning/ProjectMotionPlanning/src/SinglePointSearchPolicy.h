#pragma once
#include "IntervalSearchPolicy.h"

namespace rws_native_planning::detail {

constexpr int defaultSinglePointSearchRounds=16;
constexpr int precisionSinglePointSearchRounds=10;
constexpr const char* standardSinglePointSearchPolicy="standard_single_point_v2";
constexpr const char* precisionSinglePointSearchPolicy="precision_single_point_v1";

inline SphericalSearchStage standardSinglePointStage(const nlohmann::json& request,int round)
{
    const double angleStep=request.value("point_search_step_angle_deg",3.);
    const double rollStep=request.value("point_search_roll_step_deg",3.);
    const double distanceStep=request.value("point_search_step_distance_mm",3.);
    if(round<=3)
        return {round,round==1?30.:round==2?60.:80.,angleStep,0.,distanceStep,45.,rollStep,"fixed_distance"};
    if(round==4)return {round,80.,angleStep,.5,5.,45.,rollStep,"expand"};
    if(round==5)return {round,80.,angleStep,.6,3.,45.,rollStep,"expand_more"};
    if(round<=12)return {round,80.,angleStep,.8,3.,45.,rollStep,"dense"};

    const double step=round-12;
    const bool final=round>=defaultSinglePointSearchRounds;
    return {round,80.,std::max(1.,angleStep-step),1.,std::max(1.,3.-step),
        final?45.:45.+10.*step,final?2.:3.,final?"final":"fine"};
}

inline SphericalSearchStage precisionSinglePointStage(int round)
{
    static constexpr SphericalSearchStage stages[]={
        {1,30.,1.,0.,2.,80.,1.,"fixed_distance"},
        {2,60.,1.,0.,2.,80.,1.,"fixed_distance"},
        {3,80.,1.,0.,2.,80.,1.,"fixed_distance"},
        {4,30.,1.,.20,2.,80.,1.,"local"},
        {5,60.,1.,.40,2.,80.,2.,"expand"},
        {6,80.,2.,.60,2.,80.,2.,"expand_more"},
        {7,80.,2.,.80,2.,80.,2.,"dense"},
        {8,80.,2.,1.,2.,80.,2.,"full"},
        {9,80.,1.,1.,2.,80.,2.,"refine"},
        {10,80.,1.,1.,2.,80.,1.,"final"}
    };
    return stages[std::clamp(round,1,precisionSinglePointSearchRounds)-1];
}

}
