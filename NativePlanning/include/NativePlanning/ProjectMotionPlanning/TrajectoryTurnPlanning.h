#pragma once
#include <algorithm>
#include <cmath>
#include <limits>
#include <string>
#include <vector>

namespace rws_native_planning {
struct TrajectoryTurnPlan {
    bool success=false;
    std::vector<std::vector<double>> joints;
    std::string message;
    double minimumMargin=0,maximumJump=0;
    std::size_t conflictBegin=0,conflictEnd=0,conflictJoint=0;
    std::size_t previewPoints=0,previewSolveAttempts=0;
    double previewSeconds=0;
};

// Same IK branch only. A constant integer turn offset is selected for each
// segment; never wrap individual output points to conceal a limit conflict.
inline TrajectoryTurnPlan planTrajectoryTurns(const std::vector<std::vector<double>>& raw,
    const std::vector<double>& lower,const std::vector<double>& upper,
    std::vector<std::size_t> starts={},const std::vector<double>& seed={})
{
    constexpr double pi=3.14159265358979323846,tau=2*pi;
    TrajectoryTurnPlan out;
    if(raw.empty() || lower.empty() || lower.size()!=upper.size()) {out.message="invalid turn-plan dimensions";return out;}
    const auto n=raw.size(),d=lower.size();
    for(const auto& row:raw) if(row.size()!=d || std::any_of(row.begin(),row.end(),[](double q){return !std::isfinite(q);})) {
        out.message="whole-segment joint preview incomplete";return out;
    }
    if(!seed.empty() && (seed.size()!=d || std::any_of(seed.begin(),seed.end(),[](double q){return !std::isfinite(q);}))){out.message="invalid turn-plan seed";return out;}
    for(std::size_t j=0;j<d;++j) if(!std::isfinite(lower[j]) || !std::isfinite(upper[j]) || lower[j]>=upper[j]) {out.message="invalid real joint limits";return out;}
    starts.push_back(0);std::sort(starts.begin(),starts.end());starts.erase(std::unique(starts.begin(),starts.end()),starts.end());
    if(starts.back()>=n){out.message="invalid trajectory segment boundary";return out;}
    starts.push_back(n);out.joints=raw;
    // Only reconstruct the continuous lift for a known contiguous segment.
    for(std::size_t s=0;s+1<starts.size();++s) for(std::size_t i=starts[s]+1;i<starts[s+1];++i)
        for(std::size_t j=0;j<d;++j) {
            const double delta=std::remainder(raw[i][j]-out.joints[i-1][j],tau);
            if(std::abs(std::abs(delta)-pi)<1e-8){out.message="ambiguous 180-degree joint branch";out.joints.clear();return out;}
            out.joints[i][j]=out.joints[i-1][j]+delta;
        }
    // Per-axis exact dynamic programming across segment boundaries. Whole-
    // segment legality is hard; connection travel, then margin break ties.
    struct Node {int turn;double travel,margin;std::size_t parent;double initialTravel=0;};
    for(std::size_t j=0;j<d;++j) {
        std::vector<std::vector<Node>> layers;
        for(std::size_t s=0;s+1<starts.size();++s) {
            double lo=out.joints[starts[s]][j],hi=lo;
            for(std::size_t i=starts[s];i<starts[s+1];++i){lo=std::min(lo,out.joints[i][j]);hi=std::max(hi,out.joints[i][j]);}
            const double first=std::ceil((lower[j]-lo-1e-10)/tau),last=std::floor((upper[j]-hi+1e-10)/tau);
            if(first>last || last-first>4096 || std::abs(first)>1e8 || std::abs(last)>1e8) {
                out.conflictBegin=starts[s];out.conflictEnd=starts[s+1]-1;out.conflictJoint=j;
                out.message=first>last?"no constant legal turn branch for whole segment":"turn branch enumeration budget exceeded";
                out.joints.clear();return out;
            }
            std::vector<Node> nodes;
            for(int k=static_cast<int>(first);k<=static_cast<int>(last);++k) {
                const double margin=std::min(lo+tau*k-lower[j],upper[j]-hi-tau*k);
                Node best{k,std::numeric_limits<double>::infinity(),margin,0};
                if(s==0) {best.travel=0;best.initialTravel=seed.empty()?0:std::abs(out.joints[0][j]+tau*k-seed[j]);}
                else for(std::size_t p=0;p<layers.back().size();++p) {
                    const auto& prev=layers.back()[p];
                    const double jump=std::abs(out.joints[starts[s]][j]+tau*k-out.joints[starts[s]-1][j]-tau*prev.turn);
                    if(jump>=tau-1e-6)continue; // A whole-turn jump is never a connection.
                    const double travel=prev.travel+jump,m=std::min(prev.margin,margin);
                    if(travel<best.travel-1e-9 || (std::abs(travel-best.travel)<=1e-9 && (m>best.margin+1e-9 ||
                        (std::abs(m-best.margin)<=1e-9 && prev.initialTravel<best.initialTravel))))best={k,travel,m,p,prev.initialTravel};
                }
                if(std::isfinite(best.travel))nodes.push_back(best);
            }
            if(nodes.empty()){out.conflictBegin=starts[s]-1;out.conflictEnd=starts[s];out.conflictJoint=j;out.message="segment connection needs separately planned rewind";out.joints.clear();return out;}
            layers.push_back(std::move(nodes));
        }
        const auto& last=layers.back();std::size_t selected=0;
        for(std::size_t p=1;p<last.size();++p)if(last[p].travel<last[selected].travel-1e-9 ||
            (std::abs(last[p].travel-last[selected].travel)<=1e-9 && (last[p].margin>last[selected].margin+1e-9 ||
                (std::abs(last[p].margin-last[selected].margin)<=1e-9 && last[p].initialTravel<last[selected].initialTravel))))selected=p;
        for(std::size_t s=layers.size();s-->0;) {
            const auto node=layers[s][selected];
            for(std::size_t i=starts[s];i<starts[s+1];++i)out.joints[i][j]+=tau*node.turn;
            selected=node.parent;
        }
    }
    out.minimumMargin=std::numeric_limits<double>::infinity();
    for(std::size_t i=0;i<n;++i)for(std::size_t j=0;j<d;++j){
        out.minimumMargin=std::min(out.minimumMargin,std::min(out.joints[i][j]-lower[j],upper[j]-out.joints[i][j]));
        if(i)out.maximumJump=std::max(out.maximumJump,std::abs(out.joints[i][j]-out.joints[i-1][j]));
    }
    out.success=true;out.message="whole-segment equivalent turns selected; collision and path checks pending";return out;
}
}
