#include <NativePlanning/ProjectMotionPlanning/PlacementSearch.h>
#include <iostream>
#include <stdexcept>

using namespace rws_native_program;
void require(bool ok,const char* message){if(!ok)throw std::runtime_error(message);}
int main() {try {
    constexpr double pi=3.14159265358979323846;
    PlacementSearchOptions o;o.reference.translation()=Eigen::Vector3d(1.2,.6,1.0);o.candidateBudget=64;
    o.verticalAxis=1;o.verticalDirection=2;o.requireVertical=true;
    for(const auto& f:PlacementSearch::frames(o)) {
        require(PlacementSearch::verticalError(f,o)<1e-7,"strict axis alignment");
        require(std::abs(f.linear().determinant()-1)<1e-10,"proper rotation");
        const Eigen::Vector3d offset=f.translation()-o.reference.translation();
        require((offset.array()>=o.minimumOffset.array()-1e-8).all() && (offset.array()<=o.maximumOffset.array()+1e-8).all(),"absolute search bounds");
    }
    o.rotate=false;
    require(PlacementSearch::frames(o).empty(),"incompatible fixed orientation must not relax strict preference");
    o.reference.linear()=Eigen::AngleAxisd(-pi/2,Eigen::Vector3d::UnitX()).toRotationMatrix();
    require(!PlacementSearch::frames(o).empty(),"either axis direction includes negative vertical");
    o.verticalDirection=0;require(PlacementSearch::frames(o).empty(),"positive-up constraint enforced");
    o.verticalAxis=-1;o.requireVertical=false;o.fullBudget=4;o.endpointBudget=10;
    int controls=0,full=0;
    auto result=PlacementSearch::run(o,[&](const auto& f,PlacementCheck check) {
        PlacementEvaluation e;e.coverage=1;
        if(check==PlacementCheck::AllControls)++controls;
        if(check==PlacementCheck::FullPath){++full;e.fullPath=true;e.maxJointStep=.1;e.minimumLimitMargin=.2;}
        // A coarse winner with an unreachable interior is never accepted.
        if(check==PlacementCheck::FullPath && (f.translation()-o.reference.translation()).norm()<.01){e.fullPath=false;e.coverage=.99;}
        return e;
    });
    require(controls>0 && full>0,"all stages executed");
    require(!result.candidates.empty(),"full-path candidate found");
    for(const auto& c:result.candidates)require(c.evaluation.fullPath && c.evaluation.coverage==1,"partial result not promoted");
    result=PlacementSearch::run(o,[pi](const auto&,PlacementCheck check) {
        PlacementEvaluation e;e.coverage=1;e.fullPath=check==PlacementCheck::FullPath;e.maxJointStep=2*pi-.01;return e;
    });
    require(result.candidates.empty(),"near-full-turn discontinuity rejected");
    result=PlacementSearch::run(o,[](const auto&,PlacementCheck){PlacementEvaluation e;e.coverage=.9;return e;});
    require(result.candidates.empty(),"representative coverage cannot certify all controls");
    int checks=0;
    result=PlacementSearch::run(o,[&](const auto&,PlacementCheck){++checks;return PlacementEvaluation{};},[&]{return checks>=3;});
    require(result.cancelled && result.candidates.empty(),"cancel discards results");
    bool invalid=false;o.minimumOffset.x()=2;o.maximumOffset.x()=1;
    try{PlacementSearch::frames(o);}catch(...){invalid=true;}
    require(invalid,"inverted bounds rejected");
    std::cout<<"PlacementSearch regression passed\n";return 0;
}catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}}
