#include <NativePlanning/ProjectMotionPlanning/TrajectoryInverseKinematics.h>
#include <NativePlanning/ProjectMotionPlanning/LayeredIkGraph.h>
#include <algorithm>
#include <cmath>
#include <iostream>

using namespace rws_native_planning;
int main()
{
    int failures=0;
    const auto check=[&](bool ok,const char* label){std::cout<<(ok?"PASS ":"FAIL ")<<label<<'\n';if(!ok)++failures;};
    CartesianMultiIkOptions options;
    options.lower=std::vector<double>(6,-3.14);
    options.upper=std::vector<double>(6,3.14);
    options.model.jointNames={"a","b","c","d","e","f"};
    options.model.seedJoints={1,0,0,0,0,0};
    options.model.worldForwardKinematics=[](const std::vector<double>& q){
        auto pose=Eigen::Isometry3d::Identity();
        pose.translation()=Eigen::Vector3d(std::cos(q[0]),q[1],q[2]);
        pose.linear()=(Eigen::AngleAxisd(q[3],Eigen::Vector3d::UnitX())*
            Eigen::AngleAxisd(q[4],Eigen::Vector3d::UnitY())*
            Eigen::AngleAxisd(q[5],Eigen::Vector3d::UnitZ())).toRotationMatrix();
        return pose;
    };
    StoredMotionPlan plan;
    plan.jointNames=options.model.jointNames;
    plan.cartesianControlPoints.points.resize(2);
    for(std::size_t i=0;i<2;++i){plan.cartesianControlPoints.points[i].time=double(i);
        plan.cartesianControlPoints.points[i].tcpPose=options.model.worldForwardKinematics(options.model.seedJoints);}
    const std::vector<double> positive={1,0,0,0,0,0},negative={-1,0,0,0,0,0};
    options.cachedCandidates={{positive},{negative}};
    options.preferredJoints={positive,negative};
    LayeredIkGraphOptions graph;graph.maxJointDelta=.5;graph.maxPaths=3;
    auto initial=ProjectTrajectoryInverseKinematics::solveAllCartesianControlPoints(plan,options);
    check(initial.success && !ProjectLayeredIkGraph::filter(initial,graph).success,"Individually valid roots can leave graph disconnected");
    options.branchExpansionPoints={0,1};options.neighbourSeeds={{negative},{positive}};
    const auto expanded=ProjectTrajectoryInverseKinematics::solveAllCartesianControlPoints(plan,options);
    check(expanded.success && ProjectLayeredIkGraph::filter(expanded,graph).success,"Neighbour-guided branch expansion connects same fixed TCP targets");
    for(std::size_t i=0;i<2;++i){
        const auto& old=i==0?positive:negative;
        check(std::any_of(expanded.layers[i].candidates.begin(),expanded.layers[i].candidates.end(),[&](const auto& c){return c.joints==old;}),"Previously accepted root retained exactly");
        check(expanded.layers[i].candidates.size()>1,"Preferred continuation does not suppress alternate branches");
    }
    graph.nodeAdmissible=[](std::size_t i,const auto& c){return i==0?c.joints[0]>0:c.joints[0]<0;};
    check(!ProjectLayeredIkGraph::filter(expanded,graph).success,"Per-node acceptance still rejects unsafe connecting branches");
    options.cancelled=[](){return true;};
    check(ProjectTrajectoryInverseKinematics::solveAllCartesianControlPoints(plan,options).cancelled,"STOP cancels branch expansion");
    return failures?1:0;
}
