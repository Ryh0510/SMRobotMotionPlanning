#pragma once
#include "SinglePointSeedGrid.h"
#include <limits>
#include <stdexcept>
namespace rws_native_planning::detail {
// A compact, immutable description of the complete search space. Native batches
// address disjoint index ranges; no candidate iterator/callback feeds computation.
class IndexedSinglePointSeedGrid {
    struct Direction {Eigen::Vector3d value;double theta,phi;};
    std::vector<Direction> directions;
    std::vector<double> distances,rolls;
public:
    IndexedSinglePointSeedGrid(const Eigen::Vector3d& v0,const Eigen::Vector3d& e1,
        const Eigen::Vector3d& e2,double maxAngleDeg,double angleStepDeg,double d0,
        double lowerDistance,double upperDistance,double distanceStepMm,double rollStepDeg,double rollHalfRangeDeg) {
        constexpr double pi=3.1415926535897932384626433832795;
        const double angleStep=std::max(1e-9,angleStepDeg)*pi/180.;
        const double maxAngle=std::max(0.,maxAngleDeg)*pi/180.;
        const double distanceStep=std::max(1e-9,distanceStepMm)/1000.;
        const double lo=std::min(lowerDistance,upperDistance),hi=std::max(lowerDistance,upperDistance);
        distances.push_back(std::clamp(d0,lo,hi));
        if(hi>lo+1e-12){
            for(double d=lo;d<hi-1e-12;d+=distanceStep)distances.push_back(d);
            distances.push_back(hi);std::sort(distances.begin(),distances.end());
            distances.erase(std::unique(distances.begin(),distances.end(),[](double a,double b){return std::abs(a-b)<=1e-10;}),distances.end());
        }
        rolls={0.};
        if(rollStepDeg>1e-9){
            rolls.clear();const double step=rollStepDeg*pi/180.,half=std::clamp(rollHalfRangeDeg,0.,180.)*pi/180.;
            for(double roll=-half;roll<=half+1e-12;roll+=step)rolls.push_back(roll);
            if(rolls.empty() || rolls.back()<half-1e-12)rolls.push_back(half);
            if(rolls.empty())rolls.push_back(0.);
        }
        const auto add=[&](double theta,double phi){directions.push_back({(std::cos(theta)*v0+
            std::sin(theta)*std::cos(phi)*e1+std::sin(theta)*std::sin(phi)*e2).normalized(),theta,phi});};
        add(0.,0.);
        const int rings=std::max(0,static_cast<int>(std::ceil(maxAngle/angleStep)));
        for(int ring=1;ring<=rings;++ring){
            const double theta=std::min(maxAngle,static_cast<double>(ring)*angleStep);
            const int count=std::max(1,static_cast<int>(std::ceil(2.*pi*std::sin(theta)/angleStep)));
            const double phase=(ring%2)?pi/static_cast<double>(count):0.;
            for(int m=0;m<count;++m)add(theta,phase+2.*pi*static_cast<double>(m)/static_cast<double>(count));
        }
        if(directions.size()>std::numeric_limits<std::size_t>::max()/distances.size()/rolls.size())
            throw std::runtime_error("Native geometric candidate count overflow");
    }
    std::size_t size() const{return directions.size()*distances.size()*rolls.size();}
    SinglePointSeed at(std::size_t index) const {
        if(index>=size())throw std::out_of_range("Native geometric candidate index");
        const auto roll=index%rolls.size();index/=rolls.size();
        const auto distance=index%distances.size();index/=distances.size();
        const auto& d=directions[index];return {d.value,d.theta,d.phi,distances[distance],rolls[roll]};
    }
};
}
