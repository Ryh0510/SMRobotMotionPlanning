#include "RepresentativeIkSelection.h"
#include "NativeCollisionWorkflow.h"
#include <NativePlanning/ProjectMotionPlanning/TrajectoryInverseKinematics.h>
#include <stdexcept>
#include <iostream>
using namespace rws_native_planning;using namespace rws_native_planning::detail;
using V=std::vector<CartesianIkCandidate>;
void check(bool v,const char* text){if(!v)throw std::runtime_error(text);}
CartesianIkCandidate c(double q,int branch=0,double error=1e-8){CartesianIkCandidate v;v.joints.assign(6,q);v.tcpPoseValid=true;v.tcpPoseMatrix=nativeTcpPoseMatrix(Eigen::Isometry3d::Identity());v.positionError=v.orientationError=error;v.configuration.available=true;v.configuration.wrist=branch;return v;}
int main(){try{
 std::vector<double> a(6,0),lo(6,-3),hi(6,3);
 const std::function<std::string(const CartesianIkCandidate&)> key=[](const auto& v){return v.configuration.available?std::to_string(v.configuration.wrist):std::string();};
 check(useSingleCollisionRepresentative(true,true,false,false),"controls/dense scans included");
 check(useSingleCollisionRepresentative(true,false,true,false),"spherical search included");
 check(!useSingleCollisionRepresentative(false,true,true,false) && !useSingleCollisionRepresentative(true,true,true,true),"joint-path/fixed-joint evaluation unchanged");
 V v={c(.1,0),c(.8,1)};retainCollisionRepresentative(v,a,lo,hi,1e-6,1e-6,"1",key);check(v.size()==1 && v[0].configuration.wrist==1,"main branch preferred over closer different branch");
 v={c(.9,3),c(.2,2)};retainCollisionRepresentative(v,a,lo,hi,1e-6,1e-6,"1",key);check(v.size()==1 && v[0].joints[0]==.2,"absent main branch falls back to nearest available branch/joints");
 v={c(.4),c(-.4)};retainCollisionRepresentative(v,a,lo,hi,1e-6,1e-6);check(v.size()==1 && v[0].joints[0]==-.4,"ties deterministic lexical joint order");
 v={c(.01,1,.019),c(.3,1,.001)};retainCollisionRepresentative(v,a,lo,hi,1e-6,1e-6,"1",key);check(v[0].positionError==.001,"prefer precise roots inside branch");
 v={c(4,1),c(.3,0)};retainCollisionRepresentative(v,a,lo,hi,1e-6,1e-6,"1",key);check(v.size()==1 && v[0].configuration.wrist==0,"invalid main root cannot mask valid alternate");
 auto bad=c(0);bad.tcpPoseValid=false;v={bad};retainCollisionRepresentative(v,a,lo,hi,1e-6,1e-6);check(v.empty(),"FK invalid remains failed");
 bad=c(0);bad.joints[2]=std::numeric_limits<double>::quiet_NaN();v={bad,c(0,0,.021)};retainCollisionRepresentative(v,a,lo,hi,1e-6,1e-6);check(v.empty(),"nonfinite and beyond engineering floor rejected");
 v={};retainCollisionRepresentative(v,a,lo,hi,1e-6,1e-6);check(v.empty(),"missing IK stays missing");
 using J=nlohmann::json;
 J input={{"points",J::array()},{"minimum_clearance_enabled",true},{"minimum_clearance_m",.005}};
 for(int i=0;i<2;++i)input["points"].push_back({{"position_m",{i*.01,0.,0.}},{"quaternion_xyzw",{0.,0.,0.,1.}},
 {"time_s",double(i)},{"point_type",1},{"spray",{{"target_mm",{i*10.,0.,60.}},{"distance_mm",60.},{"axis_tool",{0.,0.,1.}}}}});
 int scans=0,controlChecks=0;J saved;
 auto evaluate=[&](const J& q)->J {
  if(q.value("native_interval_scan",false)){
   ++scans;check(q.at("collision_preferred_configuration")=="N U T","dense scan inherits initial majority");
   check(q.at("collision_configuration_reference_joints")==a,"dense scan inherits immutable reference");
   return {{"success",true},{"collision_intervals",0},{"collision_samples",0},{"unknown_samples",0},{"ik_failed_samples",0}};
  }
  ++controlChecks;J layers=J::array();for(std::size_t i=0;i<q["points"].size();++i){const auto& point=q["points"][i];
   layers.push_back({{"point_index",i},{"ik_valid_candidates",1},{"candidates",J::array({{{"valid",true},{"ik_valid",true},{"rejection",""},{"min_distance_m",.01},
    {"native_fk_tcp_pose",{{"position_m",point["position_m"]},{"quaternion_xyzw",point["quaternion_xyzw"]}}}}})}});
  }
  return {{"success",true},{"candidate_layers",layers},{"diagnostics",J::array({{{"code","collision_main_configuration_v1"},
   {"message",J{{"configuration","N U T"},{"reference_joints",a}}.dump()}}})}};
 };
 const auto report=runNativeCollisionWorkflow(input,evaluate,[](const std::string&){},[&](const J& q){saved=q;},{});
 check(report.value("success",false) && report.value("final_review_passed",false) && scans>=2 && controlChecks>=2,"initial and independent final gates exercised");
 check(saved.at("collision_preferred_configuration")=="N U T" && saved.at("collision_configuration_reference_joints")==a,"checkpoint retains soft preference");
 std::cout<<"Collision representative scope, modal preference, deterministic fallback, accuracy and fail-closed tests passed\n";return 0;
}catch(const std::exception& e){std::cerr<<e.what();return 1;}}
