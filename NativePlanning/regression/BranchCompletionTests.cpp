#include <NativePlanning/ProjectMotionPlanning/TrajectoryInverseKinematics.h>
#include <NativePlanning/ProjectMotionPlanning/LayeredIkGraph.h>
#include "M710WristBranchCompletion.h"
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
    options.seedOffset=257;
    check(ProjectTrajectoryInverseKinematics::solveAllCartesianControlPoints(plan,options).success,"Diversified seed sequence retains valid old roots");
    options.seedOffset=-1;
    check(!ProjectTrajectoryInverseKinematics::solveAllCartesianControlPoints(plan,options).success,"Negative seed offset rejected");
    options.seedOffset=100000001;
    check(!ProjectTrajectoryInverseKinematics::solveAllCartesianControlPoints(plan,options).success,"Oversized seed offset rejected");
    options.seedOffset=0;
    auto crowded=options;
    crowded.cachedCandidates={std::vector<std::vector<double>>(2100,positive),{negative}};
    crowded.maxCandidatesPerPoint=4096;
    crowded.seedOffset=257;crowded.seedCount=1;
    crowded.neighbourSeeds={{negative},{positive}};
    const auto fk=crowded.model.worldForwardKinematics;
    bool sawDiversified=false;
    crowded.model.worldForwardKinematics=[&](const auto& q){
        if(std::abs(q[0]-(-3.141592653589793+2*3.141592653589793*.251953125))<1e-8)sawDiversified=true;
        return fk(q);
    };
    const auto crowdedResult=ProjectTrajectoryInverseKinematics::solveAllCartesianControlPoints(plan,crowded);
    check(crowdedResult.success && sawDiversified,"Large cache cannot starve diversified seeds behind repeated old roots");
    // Regression for cached wrist roots: one point has only F, the next only N.
    // Merely reusing each valid cache cannot connect them. No numerical IK is
    // required to complete equivalent wrist branches, and no target is changed.
    CartesianMultiIkOptions wrist;
    constexpr double pi=3.14159265358979323846;
    wrist.lower={-pi,-pi,-pi,-2*pi,-2.,-2*pi};
    wrist.upper={pi,pi,pi,2*pi,2.,2*pi};
    wrist.model.worldForwardKinematics=[](const auto& q){
        auto p=Eigen::Isometry3d::Identity();p.translation()=Eigen::Vector3d(q[0],q[1],q[2]);
        p.linear()=(Eigen::AngleAxisd(q[3],Eigen::Vector3d::UnitX())*
            Eigen::AngleAxisd(q[4],Eigen::Vector3d::UnitY())*
            Eigen::AngleAxisd(q[5],Eigen::Vector3d::UnitX())).toRotationMatrix();return p;
    };
    wrist.classifyConfiguration=[](const auto& q){CartesianIkConfiguration c;c.available=true;c.wrist=q[4]>0?1:-1;return c;};
    StoredMotionPlan wristPlan;wristPlan.jointNames=options.model.jointNames;wristPlan.cartesianControlPoints.points.resize(2);
    const std::vector<double> f={0,0,0,.2,.6,.3},n={0,0,0,.2-pi,-.6,.3-pi};
    CartesianMultiIkResult sparse;
    for(std::size_t i=0;i<2;++i){
        wristPlan.cartesianControlPoints.points[i].time=double(i);
        wristPlan.cartesianControlPoints.points[i].tcpPose=wrist.model.worldForwardKinematics(f);
        CartesianIkLayer l;l.pointIndex=i;l.time=double(i);CartesianIkCandidate c;c.joints=i?n:f;
        for(double angle:c.joints)c.turns.push_back(int(std::floor((angle+pi)/(2*pi))));
        l.candidates.push_back(c);sparse.layers.push_back(l);
    }
    sparse.success=true;sparse.source=wristPlan;
    graph.nodeAdmissible={};graph.maxJointDelta=pi/2;
    check(!ProjectLayeredIkGraph::filter(sparse,graph).success,"Sparse cached wrist branches reproduce false disconnection");
    auto completed=sparse;
    auto stats=detail::completeM710WristBranches(wristPlan,completed,wrist);
    check(stats.added>0 && stats.affectedLayers==2 && ProjectLayeredIkGraph::filter(completed,graph).success,
        "Same-TCP wrist completion connects the whole candidate graph without numerical IK");
    check(completed.layers[0].candidates.front().joints==f && completed.layers[1].candidates.front().joints==n,
        "Completion preserves cached roots exactly");
    for(const auto& l:completed.layers)for(const auto& c:l.candidates)
        check(wrist.model.worldForwardKinematics(c.joints).matrix().isApprox(wristPlan.cartesianControlPoints.points[l.pointIndex].tcpPose.matrix(),1e-12),
            "Every completed wrist candidate retains the exact TCP");
    check(detail::completeM710WristBranches(wristPlan,completed,wrist).added==0,"Repeated completion is idempotent");
    graph.nodeAdmissible=[](std::size_t i,const auto& c){return i?c.joints[4]<0:c.joints[4]>0;};
    check(!ProjectLayeredIkGraph::filter(completed,graph).success,"Completed roots still obey physical node rejection");
    auto bounded=wrist;bounded.lower[3]=-.5;bounded.upper[3]=.5;auto tight=sparse;tight.layers.resize(1);
    stats=detail::completeM710WristBranches(wristPlan,tight,bounded);
    check(stats.added==0 && stats.limitRejected>0,"Completion does not expand physical joint limits");
    auto mismatch=wrist;mismatch.model.worldForwardKinematics=[](const auto& q){
        auto p=Eigen::Isometry3d::Identity();p.translation()=Eigen::Vector3d(q[3],q[4],q[5]);return p;};
    auto wrong=sparse;stats=detail::completeM710WristBranches(wristPlan,wrong,mismatch);
    check(stats.added==0 && stats.fkRejected>0,"Actual FK rejects wrist symmetry on incompatible kinematics");
    auto capped=wrist;capped.maxCandidatesPerPoint=2;auto partial=sparse;
    stats=detail::completeM710WristBranches(wristPlan,partial,capped);
    check(stats.truncatedLayers==2 && partial.layers[0].candidates.size()==2 && partial.layers[1].candidates.size()==2,
        "Candidate budget is bounded and truncation is explicit");
    auto stopped=wrist;stopped.cancelled=[](){return true;};auto unchanged=sparse;
    check(detail::completeM710WristBranches(wristPlan,unchanged,stopped).cancelled && unchanged.layers[0].candidates.size()==1,
        "STOP interrupts deterministic wrist completion");
    options.cancelled=[](){return true;};
    check(ProjectTrajectoryInverseKinematics::solveAllCartesianControlPoints(plan,options).cancelled,"STOP cancels branch expansion");
    return failures?1:0;
}
