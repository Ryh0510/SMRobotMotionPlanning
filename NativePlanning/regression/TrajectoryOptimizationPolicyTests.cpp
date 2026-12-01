#include "CandidatePosePool.h"
#include <NativePlanning/ProjectMotionPlanning/TrajectoryOptimization.h>
#include <iostream>
using namespace rws_native_planning::detail;
using J=nlohmann::json;
static void require(bool ok,const char* why){if(!ok)throw std::runtime_error(why);}
int main(){try {
    std::vector<double> a(6,0.),b=a;
    for(int j=0;j<6;++j){b=a;b[j]=(j==5?120.:90.)*optimizationPi/180.;require(!optimizationEdge(a,b),"Exact boundary admitted");b[j]-=1e-8;require(optimizationEdge(a,b),"Below boundary rejected");b[j]+=2e-8;require(!optimizationEdge(a,b),"Above boundary admitted");}
    b=a;b[5]=2*optimizationPi;require(!optimizationEdge(a,b),"Unwrapped full turn hidden");
    J point={{"position_m",{0.,0.,0.}},{"quaternion_xyzw",{0.,0.,0.,1.}},{"time_s",0.},{"source",{{"termination","CNT75"}}}};
    require(optimizationCnt(point)==75,"Source CNT lost");require(optimizationCnt(J::object())==100,"CNT default lost");
    J poses=J::array({originalPoseEntry(point)});
    J c={{"valid",true},{"ik_valid",true},{"min_distance_m",.001},{"q_rad",a}};
    for(int i=1;i<=80;++i){auto p=point;p["position_m"][0]=double(i)*.001;retainSafePose(poses,p,c,0.,1);}
    require(poses.size()==51 && poses[0]["original"]==true,"Pose cap or original lost");
    require(poses[1]["point"]["position_m"][0]==.001 && poses.back()["point"]["position_m"][0]==.05,"Wrong ranking retained");
    auto repeat=poses[1]["point"];retainSafePose(poses,repeat,c,0.,1);require(poses.size()==51 && poses[1]["configurations"].size()==1,"Duplicate pose/configuration retained");
    auto improved=c;improved["min_distance_m"]=1.;improved["q_rad"][0]=.1;
    const auto lastPose=poses[2]["point"];retainSafePose(poses,lastPose,improved,0.,2);
    require(poses.size()==51 && poses[1]["point"]==lastPose && poses[1]["configurations"].size()==2,"Improved configuration failed to re-rank grouped pose");
    c["valid"]=false;auto unsafe=point;unsafe["position_m"][0]=.0001;retainSafePose(poses,unsafe,c,0.,1);require(poses[1]["point"]==lastPose,"Unsafe pose entered pool");
    J archive={{"candidate_format","rws.free.oringe"},{"candidate_format_version",1},{"points",J::array({point})},{"candidate_layers",J::array({{{"point_index",0},{"poses",poses}}})},{"qualified",true},{"joint_points",J::array({1})}};
    validateOptimizationArchive(archive);
    auto imported=J::parse(rws_native_planning::importTrajectoryCandidateArchive(archive.dump()));
    require(!imported["qualified"].get<bool>() && !imported.contains("joint_points") && imported["candidate_layers"][0]["poses"][1]["configurations"].empty(),"Imported safety credentials trusted");
    require(imported["candidate_layers"][0]["poses"][1].contains("proposed_configurations"),"Proposed configurations lost");
    archive["candidate_layers"][0]["poses"].push_back(poses[1]);bool rejected=false;try{validateOptimizationArchive(archive);}catch(...){rejected=true;}require(rejected,"51 safe poses admitted");
    std::cout<<"PASS strict continuity, CNT, top50 stable pool and untrusted archive import\n";return 0;
}catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}}
