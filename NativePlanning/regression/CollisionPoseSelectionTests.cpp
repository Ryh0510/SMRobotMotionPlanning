#include "CollisionPoseSelection.h"
#include "NativeCollisionWorkflow.h"
#include <Eigen/Geometry>
#include <iostream>
#include <algorithm>
#include <vector>
using namespace rws_native_planning::detail;
using J=nlohmann::json;
static void check(bool ok,const char* text){if(!ok)throw std::runtime_error(text);}
int main(){try {
    const double radians=3.14159265358979323846/180.;
    // Measured causal contrast: the two original-reference deviations, not their pairwise distance.
    for(double minimum:{0.,.005}) {
        const auto good=collisionPoseRank(true,.005816439320047775,minimum,.011524147030675424,10.439211706013007*radians);
        const auto bad=collisionPoseRank(true,.006480942662406564,minimum,.03296466892904037,20.8718384738802*radians);
        check(betterCollisionPose(good,bad),
            "Qualified ranking must favor the closer pose in the measured contrast");
    }
    const QualifiedMovementRange exampleRange{0.,.020};
    const auto qualified=[&](double gap,double minimum,double tcp,double angle){
        auto rank=collisionPoseRank(true,gap,minimum,tcp,angle);
        scoreQualifiedPose(rank,exampleRange);
        return rank;
    };
    auto tilted=collisionPoseRank(true,.015,.010,.050,.52,0.);
    auto shifted=collisionPoseRank(true,.015,.010,.005,0.,.005);
    QualifiedMovementRange range;range.include(tilted);range.include(shifted);
    scoreQualifiedPose(tilted,range);scoreQualifiedPose(shifted,range);
    check(betterCollisionPose(shifted,tilted),"Shorter TCP movement can outweigh a spray distance change");
    const auto p42=collisionPoseRank(true,.025187926,.010,.042139062,17.0811506*radians,.028);
    const auto p47=collisionPoseRank(true,.019619654,.010,.041342824,12.7998985*radians,.036);
    const auto p13=collisionPoseRank(true,.021785614,.010,.050912328,11.3091094*radians,.048);
    check(std::abs(p42.score*100.+154.0082253)<1e-4 && betterCollisionPose(p42,p47) &&
          betterCollisionPose(p47,p13),"P1958 must continue penalizing spray and TCP beyond both scales");
    for(bool direct:{false,true}) {
        const auto a=collisionPoseRank(true,.01891,.010,.05750,30.40*radians,.015,direct);
        const auto b=collisionPoseRank(true,.01579,.010,.04975,24.*radians,.020,direct);
        check(betterCollisionPose(b,a)==direct,"P1980 scoring method must change the winner");
        if(direct)check(std::abs(b.score+(.35*20+.25*49.75+.30*24-.10*15.79))<1e-9,
            "Direct penalty must use millimetres and degrees");
    }
    J signedPoint={{"spray",{{"source_distance_mm",-5.},{"distance_mm",-5.}}}};
    check(std::abs(*sprayDeltaM(signedPoint,5.)-.010)<1e-12 && *sprayDeltaM(signedPoint,-5.)==0.,"Signed spray distance across zero");
    const auto baseline=qualified(.006,.005,.01,10*radians);
    check(std::abs(baseline.score-(.10/6.+.30+.15))<1e-12 &&
          collisionPoseSelectionDescription(.005).at("weights")==J{{"clearance",.10},{"spray_distance_change",.35},{"tcp",.25},{"orientation",.3}},
          "Non-spray baseline or combined spray weights changed");
    check(std::abs(baseline.tcpCost-.5)<1e-12 && std::abs(baseline.orientationCost-.5)<1e-12,"Normalization units or scales changed");
    check(betterCollisionPose(qualified(.007,.005,.01,10*radians),baseline),"Clearance reward not monotone");
    check(betterCollisionPose(qualified(.006,.005,.005,10*radians),baseline),"TCP movement penalty missing");
    check(betterCollisionPose(qualified(.006,.005,.01,5*radians),baseline),"Orientation penalty missing");
    const double lowGain=collisionPoseRank(true,.007,.005,0.,0.).score-collisionPoseRank(true,.006,.005,0.,0.).score;
    const double highGain=collisionPoseRank(true,.107,.005,0.,0.).score-collisionPoseRank(true,.106,.005,0.,0.).score;
    check(lowGain>highGain && highGain>0.,"Clearance benefit is not saturating");
    const auto near=collisionPoseRank(false,.0039,.005,0.,0.);
    const auto far=collisionPoseRank(false,.004,.005,.2,2.);
    check(betterCollisionPose(near,far),"Fallback must account for position and orientation, not just maximum gap");
    const auto largerGap=collisionPoseRank(false,.0049,.005,.005,5*radians);
    check(betterCollisionPose(largerGap,near),"Fallback must favor a meaningful gain in clearance");
    check(std::abs(largerGap.score-(.7*.98+.15*2./3.+.15*2./3.))<1e-12 &&
          collisionPoseSelectionDescription(.005).at("fallback_weights")==J{{"clearance",.7},{"tcp",.15},{"orientation",.15}},
          "The fallback score and reported weights must use 70/15/15");
    check(betterCollisionPose(baseline,collisionPoseRank(false,100.,.005,0.,0.)),"Weighted fallback defeated a qualified candidate");
    check(!collisionPoseRank(true,.005,.005,0.,0.).valid,"Strict equality admitted to weighted scoring");
    check(!collisionPoseRank(true,NAN,.005,0.,0.).valid && !collisionPoseRank(true,.006,.005,INFINITY,0.).valid,"Nonfinite measurements entered scoring");
    std::vector<CollisionPoseRank> ranks={near,far,baseline,collisionPoseRank(true,.008,.005,.005,.02),collisionPoseRank(true,.007,.005,.1,.5)};
    const auto reduce=[](const auto& values){CollisionPoseRank best;for(const auto& v:values)if(betterCollisionPose(v,best))best=v;return best;};
    const auto expected=reduce(ranks).json();
    for(int round=0;round<20;++round){std::rotate(ranks.begin(),ranks.begin()+1,ranks.end());check(reduce(ranks).json()==expected,"Maximum native batch partition/order changed ranking");}
    // Rigid frame changes and quaternion sign do not change costs.
    const Eigen::Quaterniond a(Eigen::AngleAxisd(.2,Eigen::Vector3d::UnitZ())),b(Eigen::AngleAxisd(.4,Eigen::Vector3d::UnitY()));
    const Eigen::Quaterniond frame(Eigen::AngleAxisd(.8,Eigen::Vector3d(1.,2.,3.).normalized()));
    const Eigen::Vector3d x(.1,.2,.3),y(.2,.1,.3),t(3.,2.,1.);
    const auto native=collisionPoseRank(true,.006,.005,(x-y).norm(),a.angularDistance(b));
    const auto transformed=collisionPoseRank(true,.006,.005,((frame*x+t)-(frame*y+t)).norm(),(frame*a).angularDistance(frame*b));
    check(std::abs(native.score-transformed.score)<1e-12,"World/request frame mismatch in ranking");
    Eigen::Quaterniond negative=a;negative.coeffs()*=-1.;check(a.angularDistance(negative)<1e-12,"Quaternion sign interpreted as orientation change");
    J input={{"minimum_clearance_enabled",true},{"minimum_clearance_m",.005},{"point_search_rounds",1},
        {"interval_repair_rounds",2},{"spray_distance_adjustment_range_mm",100.},{"points",J::array()},
        {"collision_workflow_state",{{"policy_version",2},{"control_round",1},{"interval_round",1},{"search_cache",{{"old_maximum_gap_selection",nullptr}}}}}};
    for(int i=0;i<2;++i)input["points"].push_back({{"position_m",{.01*i,0.,0.}},{"quaternion_xyzw",{0.,0.,0.,1.}},
        {"point_type",1},{"time_s",double(i)},{"spray",{{"target_mm",{10.*i,0.,60.}},{"axis_tool",{0.,0.,1.}},{"distance_mm",60.},{"source_distance_mm",60.}}}});
    J saved;int scans=0;bool chosen=false;
    const auto result=runNativeCollisionWorkflow(input,[&](const J& q)->J {
        if(q.value("native_interval_scan",false)) {
            ++scans;chosen=q["points"][0]["position_m"][1].get<double>()>.011 && q["points"][0]["position_m"][1].get<double>()<.012;
            return {{"success",chosen},{"collision_intervals",chosen?0:1},{"collision_samples",chosen?0:5},
                {"safe_intervals",chosen?1:0},{"unknown_samples",0},{"ik_failed_samples",0},
                {"collision_ranges",chosen?J::array():J::array({{{"edge_index",0},{"start_sample",5},{"end_sample",5}}})}};
        }
        J layers=J::array();
        for(std::size_t i=0;i<q["points"].size();++i) {
            const auto candidate=[&](double gap,double offset,double degrees,bool ik=true){
                auto position=q["points"][i]["position_m"];position[1]=offset;
                Eigen::Quaterniond rotation(Eigen::AngleAxisd(degrees*radians,Eigen::Vector3d::UnitZ()));
                return J{{"valid",true},{"ik_valid",ik},{"rejection",""},{"min_distance_m",gap},
                    {"native_fk_tcp_pose",{{"position_m",position},{"quaternion_xyzw",{rotation.x(),rotation.y(),rotation.z(),rotation.w()}}}}};
            };
            J candidates=q.value("single_point_coverage",false)?J::array({candidate(.006480942662406564,.03296466892904037,20.8718384738802),
                candidate(.005816439320047775,.011524147030675424,10.439211706013007),candidate(100.,0.,0.,false)}):
                J::array({candidate(.006,q["points"][i]["position_m"][1].get<double>(),0.)});
            layers.push_back({{"point_index",i},{"ik_valid_candidates",1},{"candidates",candidates}});
        }
        return {{"success",true},{"candidate_layers",layers}};
    },[](const std::string&){},[&](const J& q){saved=q;},{});
    check(result.value("success",false) && result.value("final_review_passed",false) && scans>=3,"Weighted choice bypassed complete and independent interval review");
    check(!saved["collision_workflow_state"]["search_cache"].contains("old_maximum_gap_selection"),"Old cached selections survived the policy migration");
    check(saved["collision_workflow_state"]["candidate_selection_policy"]==collisionPoseSelectionPolicy,"Policy version missing from checkpoint");
    check(saved["points"][0]["collision_selection"]["qualified"]==true,"Selected ordinary point lacks scoring evidence");
    std::cout<<"Weighted selection, actual tradeoff, safety gates, batch order, frames, cache migration and full review passed.\n";return 0;
}catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}}
