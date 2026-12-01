#include <nlohmann/json.hpp>
#include <NativePlanning/ProjectMotionPlanning/VirtualBaffleEnvironment.h>
#include <NativePlanning/ProjectMotionPlanning/ExternalTrajectoryEvaluation.h>
#include <NativePlanning/ProjectMotionPlanning/ExternalPlanningJson.h>
#include <NativePlanning/ProjectMotionPlanning/ExternalWorkpiecePlanning.h>
#include <NativePlanning/ProjectMotionPlanning/CdfQpTrajectoryRepair.h>
#include "CdfQueryBatch.h"
#include "PointSearchPopulation.h"
#include <filesystem>
#include <fstream>
#include <iostream>
#include <chrono>
#include <algorithm>

using namespace rws_native_planning;
int main()
{
    int failures=0;
    const auto check=[&](bool ok,const char* message) { std::cout<<(ok?"PASS ":"FAIL ")<<message<<'\n'; if(!ok) ++failures; };
    {
        using namespace ModelTrajPlan;using V3=Eigen::Vector3d;using V2=Eigen::Vector2d;
        ModelData tube;
        const auto add=[&](V3 a,V3 b,V3 c){for(const V3& p:{a,b,c}){tube.mainModelData_.m_indices.push_back(unsigned(tube.mainModelData_.m_vertices.size()/3));for(int j=0;j<3;++j)tube.mainModelData_.m_vertices.push_back(float(p[j]));}};
        const V2 ring[4]={{-1,-1},{1,-1},{1,1},{-1,1}};
        for(int i=0;i<4;++i){auto a=ring[i],b=ring[(i+1)%4];V3 l(a.x(),a.y(),-1),r(b.x(),b.y(),-1),u(2*a.x(),2*a.y(),1),v(2*b.x(),2*b.y(),1),m=(u+v)/2;
            add(l,r,m);add(l,m,u);add(r,v,m);}
        auto b=rws_native_baffle::buildVirtualBaffle(tube);
        if(!b.enabled)std::cout<<"Baffle diagnostic: "<<b.diagnostic<<" / rims="<<b.topology.loopCount<<" / residual="<<b.maxResidual<<" / match="<<b.correspondenceRms<<std::endl;
        check(b.enabled && b.topology.loopCount==2 && b.contours.size()==1,"Two unlabeled rims with unequal sampling generate a baffle");
        check(std::abs(b.center.z())<1e-7 && b.maxResidual<1e-7 && std::abs(b.thickness-.001)<1e-12,"Midpoint fit uses metres and default 1 mm thickness");
        const auto uv=[&](const V3& p){return V2(b.axisX.dot(p-b.center),b.axisY.dot(p-b.center));};
        check(b.apertureContains(uv(V3::Zero())) && !b.apertureContains(uv(V3(2,0,0))),"Only central mesh section is permitted");
        check(!b.intersectsTriangle({V3(0,0,-.1),V3(.1,0,.1),V3(0,.1,.1)}),"Tool crossing through aperture is permitted");
        check(b.intersectsTriangle({V3(1000,0,-.1),V3(1000.1,0,.1),V3(1000,.1,.1)}),"Baffle remains infinite far beyond display patch");
        check(!b.intersectsTriangle({V3(2,0,.002),V3(3,0,.002),V3(2,1,.002)}) && b.intersectsTriangle({V3(2,0,.0004),V3(3,0,.0004),V3(2,1,.0004)}),"Physical slab thickness is checked rather than a zero-thickness plane");
        check(b.intersectsTriangle({V3(2,0,.002),V3(3,0,.002),V3(2,1,.002)},.002),"Configured clearance additionally inflates the slab");
        check(!b.displayTriangles(4).empty(),"Forbidden plane has a renderable semi-transparent mesh");
        rws_native_baffle::VirtualBaffle multi;multi.enabled=true;multi.contours={{{-2,-2},{2,-2},{2,2},{-2,2}},{{-.2,-.2},{.2,-.2},{.2,.2},{-.2,.2}}};
        check(!multi.apertureContains(V2::Zero()) && multi.apertureContains(V2(1,0)),"Nested section loops preserve forbidden islands");
        check(multi.intersectsTriangle({V3(-1,-1,0),V3(1,-1,0),V3(0,1,0)}),"Forbidden island enclosed in a triangle is detected");
        check(!rws_native_baffle::buildVirtualBaffle(ModelData{}).enabled,"Missing boundaries default to disabled");
        auto bad=tube;for(int i=0;i<9;++i)bad.mainModelData_.m_vertices.push_back(tube.mainModelData_.m_vertices[i]);for(int i=0;i<3;++i)bad.mainModelData_.m_indices.push_back(unsigned(tube.mainModelData_.m_vertices.size()/3+i));
        check(!rws_native_baffle::buildVirtualBaffle(bad).enabled,"Nonmanifold or branching boundaries default to disabled");
        auto warped=tube;for(size_t i=0;i<warped.mainModelData_.m_vertices.size();i+=3)if(warped.mainModelData_.m_vertices[i+2]>0)warped.mainModelData_.m_vertices[i+2]+=warped.mainModelData_.m_vertices[i]*warped.mainModelData_.m_vertices[i+1]*.1f;
        const auto nonplanar=rws_native_baffle::buildVirtualBaffle(warped);
        check(!nonplanar.enabled && nonplanar.maxResidual>.002,"Nonplanar midpoint fit reports residual and defaults disabled");
    }
    {
        check(pointSearchRank(false,"virtual_baffle_collision",.15)==pointSearchRank(false,"virtual_baffle_collision",.9),"Unrelated detector distance cannot improve a baffle collision score");
        check(pointSearchRank(false,"near_singular_state",.9)<pointSearchRank(true,"",0),"Singular candidates cannot outrank feasible candidates");
        check(pointSearchRank(false,"not_checked",.9)<pointSearchRank(false,"state_in_collision",0),"Unchecked states never receive measured collision fitness");
        for(int algorithm=0;algorithm<=3;++algorithm) {
            PointSearchSchedule schedule(algorithm);
            bool fixed=true;
            for(int i=0;i<2048;++i){fixed=fixed && schedule.begin()==algorithm;schedule.feedback(i%7==0);}
            check(fixed,"One algorithm stays fixed through all attempts, improvements and stalls");
        }
    }
    for(int strategy=1;strategy<=3;++strategy) {
        PointSearchPopulation search(41,PointSearchPopulation::X::Zero());
        PointSearchPopulation::X target;target<<.35,-.25,.2,.4;
        double best=100;bool bounded=true;
        for(int i=0;i<2400;++i) {
            const auto x=search.ask(strategy);
            bounded=bounded && x.allFinite() && x.head<3>().norm()<=1+1e-12 && std::abs(x[3])<=1;
            const double error=(x-target).squaredNorm();best=std::min(best,error);
            search.tell({-error,0,false});
        }
        check(bounded,"population respects rotation ball and distance bounds");
        std::cout<<"POPULATION_BEST strategy="<<strategy<<" error="<<best<<std::endl;
        check(best<.02,"population learns measured objective (GA/DE/CMA-ES)");
    }
    check(!PointSearchPopulation::Fitness{-1,0,false}.better({-1,0,false}),"unknown penetration does not invent improvement");
    auto dir=std::filesystem::temp_directory_path()/std::filesystem::path("rws-external-test-"+
        std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
    std::filesystem::create_directories(dir);
    {
        std::ofstream out(dir/"robot.urdf");
        out<<"<robot name='external'><link name='base'/>";
        const char* axes[]={"0 0 1","0 1 0","0 1 0","1 0 0","0 1 0","1 0 0"};
        const char* offsets[]={"0 0 0.4","0.1 0 0.1","0.4 0 0","0.3 0 0","0.1 0 0","0.1 0 0"};
        for(int j=0;j<6;++j) {
            out<<"<link name='l"<<j<<"'><collision><geometry><box size='0.02 0.02 0.02'/></geometry></collision></link>"
                <<"<joint name='j"<<j<<"' type='revolute'><parent link='"<<(j==0?"base":"l"+std::to_string(j-1))
                <<"'/><child link='l"<<j<<"'/><origin xyz='"<<offsets[j]<<"'/><axis xyz='"<<axes[j]
                <<"'/><limit lower='-3.14' upper='3.14' effort='100' velocity='2'/></joint>";
        }
        out<<"</robot>";
        std::ofstream stl(dir/"part.stl");
        stl<<"solid part\n";
        const double v[4][3]={{0,0,0},{.1,0,0},{0,.1,0},{0,0,.1}};
        const int faces[4][3]={{0,2,1},{0,1,3},{0,3,2},{1,2,3}};
        for(const auto& f:faces) {
            stl<<"facet normal 0 0 0\nouter loop\n";
            for(int i:f) stl<<"vertex "<<v[i][0]<<' '<<v[i][1]<<' '<<v[i][2]<<'\n';
            stl<<"endloop\nendfacet\n";
        }
        stl<<"endsolid part\n";
    }
    {
        // Full scene test: links crossing the forbidden slab must produce stable
        // object/link identities for visualization, then clear when moved away.
        std::ofstream tube(dir/"tube.stl");tube<<"solid tube\n";
        const Eigen::Vector2d ring[4]={{-1,-1},{1,-1},{1,1},{-1,1}};
        for(int i=0;i<4;++i){const auto a=ring[i],b=ring[(i+1)%4];
            Eigen::Vector3d p[4]={{a.x(),a.y(),-1},{b.x(),b.y(),-1},{b.x(),b.y(),1},{a.x(),a.y(),1}};
            for(const auto& f:std::vector<std::array<int,3>>{{0,1,2},{0,2,3}}){tube<<"facet normal 0 0 0\nouter loop\n";
                for(int j:f)tube<<"vertex "<<p[j].x()<<' '<<p[j].y()<<' '<<p[j].z()<<'\n';
                tube<<"endloop\nendfacet\n";}}
        tube<<"endsolid tube\n";tube.close();
        simulation_project::ProjectDocument scene;
        simulation_project::RobotDesc r;r.id="baffle_robot";r.sourceType="urdf";r.sourcePath=(dir/"robot.urdf").generic_u8string();r.baseTransform.x=3;
        scene.robots.push_back(r);
        simulation_project::SceneObjectDesc o;o.id="baffle_part";o.sourcePath=(dir/"tube.stl").generic_u8string();o.objectType="workpiece";o.transform.z=-.6;scene.objects.push_back(o);
        simulation_runtime::ProjectSimulationRuntime rt;const auto loaded=rt.loadProject(scene,dir);
        check(loaded.success,"Load baffle presentation identity fixture");
        if(loaded.success){VirtualBaffleEnvironment env;env.build(rt);std::string reason;std::vector<VirtualBaffleContact> hits;
            check(!env.validState(rt,0,reason,&hits) && !hits.empty() && hits.front().objectId=="baffle_part" && hits.front().robotId=="baffle_robot" && hits.front().link=="l0",
                "Forbidden slab crossing identifies actual colliding robot link for red highlight");
            std::string fast;check(!env.validState(rt,0,fast) && fast==reason,"Presentation and solver share identical baffle collision decision");
            simulation_project::TransformDesc base;base.x=0;rt.setRobotBaseTransform("baffle_robot",base);
            check(env.validState(rt,0,reason,&hits) && hits.empty() && reason.empty(),"Moving into aperture clears baffle contact identities and red highlight");
        }
    }
    simulation_project::ProjectDocument document;
    simulation_project::RobotDesc robot; robot.id="robot"; robot.sourceType="urdf"; robot.sourcePath=(dir/"robot.urdf").generic_u8string();
    document.robots.push_back(robot);
    simulation_project::CollisionSelectionSetDesc a,b; a.id="robot_set"; b.id="part_set";
    simulation_project::CollisionSelectionSetMemberDesc member; member.robotId="robot"; a.members.push_back(member);
    member={}; member.objectId="part"; b.members.push_back(member);
    document.collision.selectionSets={a,b};
    simulation_project::CollisionDetectorDesc detector; detector.id="check"; detector.type="SelectedObjects"; detector.queryPolicy="BetweenSets";
    detector.selectionSetAId=a.id; detector.selectionSetBId=b.id; document.collision.detectors.push_back(detector);
    ExternalTrajectoryEvaluationRequest request;
    request.plan.robotId="robot"; for(int i=0;i<6;++i) request.plan.jointNames.push_back("j"+std::to_string(i));
    request.tcpLinkName="l5"; request.collisionDetectorIds={"check"};
    simulation_project::SceneObjectDesc part; part.id="part"; part.sourcePath=(dir/"part.stl").generic_u8string(); part.transform.x=10;
    request.workpiece=part;
    request.ik.model.seedJoints={.2,-.4,.5,.2,.6,-.2}; request.ik.seedCount=2;
    request.ik.maxIterations=100;
    simulation_runtime::ProjectSimulationRuntime runtime;
    const auto loaded=runtime.loadProject(document,dir);
    check(loaded.success,"Load independent six-axis URDF");
    if(loaded.success) {
        runtime.setRobotJointValues("robot",request.plan.jointNames,request.ik.model.seedJoints);
        robottrajectory::TimedCartesianPoint point;
        point.tcpPose=runtime.robot("robot")->instance->getLinkTransform("l5");
        request.plan.cartesianControlPoints.points={point,point}; request.plan.cartesianControlPoints.points[1].time=1;
        std::vector<std::string> progressEvents;
        request.returnCandidates=true;
        request.progress=[&](const std::string& value){progressEvents.push_back(value);};
        auto evaluated=ProjectExternalTrajectoryEvaluator::evaluate(document,dir,request);
        for(const auto& d:evaluated.diagnostics) std::cout<<d.code<<": "<<d.message<<'\n';
        check(evaluated.success && evaluated.plan.trajectory.points.size()==2,"External STL and actual-model trajectory evaluation");
        check(document.objects.empty(),"Private workpiece import does not mutate input document");
        check(std::any_of(progressEvents.begin(),progressEvents.end(),[](const auto& e){
            return e.find("\"type\":\"point_validation\"")!=std::string::npos && e.find("\"passed\":2")!=std::string::npos;
        }),"Live point progress counts feasible points rather than IK root count");
        auto batch=request; batch.controlPointsOnly=true;batch.independentPointsOnly=true;
        batch.plan.cartesianControlPoints.points.resize(1);
        const auto singleBatch=ProjectExternalTrajectoryEvaluator::evaluate(document,dir,batch);
        check(singleBatch.success && singleBatch.plan.trajectory.points.empty() && singleBatch.continuousPaths.empty(),
            "Single independent point validates without claiming a connected path");
        batch.plan.cartesianControlPoints.points.push_back(batch.plan.cartesianControlPoints.points.front());
        batch.plan.cartesianControlPoints.points.back().time=1;
        batch.plan.cartesianControlPoints.points.back().tcpPose.translation().x()=1000;
        const auto partialBatch=ProjectExternalTrajectoryEvaluator::evaluate(document,dir,batch);
        check(!partialBatch.success && partialBatch.candidateRejections.size()==2 &&
            std::any_of(partialBatch.candidateRejections.front().begin(),partialBatch.candidateRejections.front().end(),
                [](const auto& reason){return reason.empty();}),
            "Missing IK at one point does not skip collision checks on other batch points");
        batch.controlPointsOnly=false;
        check(!ProjectExternalTrajectoryEvaluator::evaluate(document,dir,batch).success,
            "Independent point mode cannot claim interpolation validation");
        auto cachedRequest=request; cachedRequest.returnCandidates=true;
        {
            auto search=request;search.controlPointsOnly=true;
            auto cacheDocument=document;cacheDocument.objects.push_back(part);search.workpiece.reset();
            search.candidateCache=std::make_shared<CandidateValidationCache>();
            search.candidateCacheContext="native-scene-context";
            std::vector<nlohmann::json> events;
            search.progress=[&](const std::string& event){if(!event.empty() && event.front()=='{')events.push_back(nlohmann::json::parse(event));};
            const auto first=ProjectExternalTrajectoryEvaluator::evaluate(cacheDocument,dir,search);
            events.clear();
            const auto reused=ProjectExternalTrajectoryEvaluator::evaluate(cacheDocument,dir,search);
            const auto reusedCount=[&](){std::size_t value=0;for(const auto& event:events)if(event.value("type","")=="point_validation")value=event.value("reused_candidates",0);return value;};
            check(first.success && reused.success && reusedCount()>0,"Native-owned successful candidate cache reused in same search scene");
            auto changed=search;changed.minimumSingularValue=1e6;
            check(!ProjectExternalTrajectoryEvaluator::evaluate(cacheDocument,dir,changed).success,"Changed singularity acceptance cannot reuse prior pass");
            events.clear();search.candidateCacheContext="changed-scene";
            ProjectExternalTrajectoryEvaluator::evaluate(cacheDocument,dir,search);
            check(!search.candidateCache->passed.empty(),"New scene builds a new candidate cache");
            auto broken=search;broken.continuousPathCount=0;
            check(!ProjectExternalTrajectoryEvaluator::evaluate(cacheDocument,dir,broken).success && search.candidateCache->passed.empty(),"Invalid validation request invalidates native candidate cache");
            events.clear();search.verificationTrajectory=first.plan.trajectory;
            check(ProjectExternalTrajectoryEvaluator::evaluate(cacheDocument,dir,search).success && reusedCount()==0,"Independent exact-joint replay bypasses candidate cache");
        }
        const auto firstCache=ProjectExternalTrajectoryEvaluator::evaluate(document,dir,cachedRequest);
        for(const auto& layer:firstCache.candidateLayers) {
            std::vector<std::vector<double>> roots;
            for(const auto& c:layer.candidates) roots.push_back(c.joints);
            cachedRequest.ik.cachedCandidates.push_back(std::move(roots));
        }
        const auto cached=ProjectExternalTrajectoryEvaluator::evaluate(document,dir,cachedRequest);
        check(cached.success && cached.candidateLayers.front().message.find("Reused")!=std::string::npos,
            "Unchanged actual-model roots reuse IK but still validate path");
        auto continuation=request;
        continuation.ik.preferredJoints={request.ik.model.seedJoints,request.ik.model.seedJoints};
        const auto continued=ProjectExternalTrajectoryEvaluator::evaluate(document,dir,continuation);
        check(continued.success && continued.candidateLayers.front().message.find("Continued")==0 &&
            continued.candidateLayers.front().candidates.size()==1,
            "Preferred chain continues locally with one root and full native validation");
        continuation.ik.preferredJoints[0][0]=1e20;
        const auto fallback=ProjectExternalTrajectoryEvaluator::evaluate(document,dir,continuation);
        check(fallback.success && fallback.candidateLayers.front().message.find("Continued")!=0,
            "Invalid continuation seed falls back to bounded multistart search");
        continuation=request; continuation.ik.preferredJoints={request.ik.model.seedJoints,request.ik.model.seedJoints};
        continuation.minimumSingularValue=1e6;
        check(!ProjectExternalTrajectoryEvaluator::evaluate(document,dir,continuation).success,
            "Local continuation cannot bypass singularity validation");
        cachedRequest.ik.cachedCandidates[0][0][0]+=.5;
        const auto staleCache=ProjectExternalTrajectoryEvaluator::evaluate(document,dir,cachedRequest);
        check(staleCache.success && staleCache.candidateLayers.front().message.find("Reused")==std::string::npos,
            "Stale cached root is rejected by actual FK and freshly solved");
        cachedRequest.minimumSingularValue=1e6;
        progressEvents.clear();
        check(!ProjectExternalTrajectoryEvaluator::evaluate(document,dir,cachedRequest).success,
            "Cached roots cannot bypass fresh singularity validation");
        check(std::any_of(progressEvents.begin(),progressEvents.end(),[](const auto& e){
            return e.find("\"type\":\"point_validation\"")!=std::string::npos && e.find("\"passed\":0")!=std::string::npos;
        }),"IK roots failing singularity checks are not counted as passing points");
        auto relative=request; relative.frame=ExternalTrajectoryFrame::Workpiece; relative.workpieceId="part";
        for(auto& p:relative.plan.cartesianControlPoints.points) p.tcpPose.translation().x()-=10;
        check(ProjectExternalTrajectoryEvaluator::evaluate(document,dir,relative).success,"Workpiece frame transforms targets into world");
        WorkpiecePoseSearchOptions search; search.enabled=true; search.maxCandidates=3; search.requireYVertical=false;
        search.lowerPosition=search.upperPosition=Eigen::Vector3d(10,0,0);
        search.lowerRpy=search.upperRpy=Eigen::Vector3d::Zero();
        auto searchRequest=relative; searchRequest.workpiece->transform.x=11;
        const auto searched=ProjectExternalWorkpiecePlanner::plan(document,dir,searchRequest,search);
        check(searched.evaluation.success && searched.selectedWorkpiecePose && searched.selectedWorkpiecePose->x==10 &&
            searched.rejectedByConstraints==1,"Hard pose bounds reject original pose and search finds a validated replacement");
        auto impossible=relative; impossible.minimumSingularValue=1e6;
        const auto exhausted=ProjectExternalWorkpiecePlanner::plan(document,dir,impossible,search);
        check(!exhausted.evaluation.success && exhausted.attempts.size()==3 && exhausted.evaluation.retryWorkpiecePose,
            "Failed path validation feeds back into subsequent bounded pose candidates");
        search.requireYVertical=true;
        search.lowerRpy=Eigen::Vector3d(-3.14,-3.14,-3.14); search.upperRpy=-search.lowerRpy;
        simulation_project::TransformDesc vertical; vertical.x=10; vertical.roll=1.5707963267948966;
        check(ProjectExternalWorkpiecePlanner::poseAllowed(vertical,search),"UF2 Y axis vertical hard constraint accepts aligned pose");
        vertical.roll=0;
        check(!ProjectExternalWorkpiecePlanner::poseAllowed(vertical,search),"UF2 Y axis hard constraint rejects unaligned pose");
        auto optimizedRequest=request; optimizedRequest.optimizeAvoidance=true; optimizedRequest.optimizationIterations=1;
        const auto optimized=ProjectExternalTrajectoryEvaluator::evaluate(document,dir,optimizedRequest);
        for(const auto& d:optimized.diagnostics) std::cout<<"OPT "<<d.code<<": "<<d.message<<'\n';
        check(optimized.success,"Generic avoidance mode publishes only an independently validated path");
        auto replay=request; replay.verificationTrajectory=optimized.plan.trajectory;
        const auto replayed=ProjectExternalTrajectoryEvaluator::evaluate(document,dir,replay);
        check(replayed.success,"Exact returned joint trajectory passes independent fresh-scene replay");
        check(replay.verificationTrajectory.points.size()>replay.plan.cartesianControlPoints.points.size(),
            "Fresh-scene replay exercises more dense samples than source controls");
        check(replayed.candidateLayers.size()==replay.verificationTrajectory.points.size(),
            "Every dense replay sample receives candidate collision validation");
        replay.verificationTrajectory.points.front().q[0]+=.8;
        check(!ProjectExternalTrajectoryEvaluator::evaluate(document,dir,replay).success,
            "Independent replay rejects tampered joints rather than finding replacement IK");
        replay=request; replay.verificationTrajectory=optimized.plan.trajectory;
        replay.verificationTrajectory.points.back().time+=1;
        check(!ProjectExternalTrajectoryEvaluator::evaluate(document,dir,replay).success,"Replay cannot omit original time coverage");
        auto multiple=document;
        auto extraDetector=multiple.collision.detectors.front(); extraDetector.id="check_second";
        multiple.collision.detectors.push_back(extraDetector);
        optimizedRequest.collisionDetectorIds.push_back("check_second");
        const auto multipleResult=ProjectExternalTrajectoryEvaluator::evaluate(multiple,dir,optimizedRequest);
        check(multipleResult.success && multiple.robots.size()==1,"Generic repair retains multiple selected detectors without inserting a legacy obstacle");
        auto blocked=request;
        auto middleJoints=request.ik.model.seedJoints; middleJoints[0]=.4;
        runtime.setRobotJointValues("robot",request.plan.jointNames,middleJoints);
        const auto middlePose=runtime.robot("robot")->instance->getLinkTransform("l5");
        auto endJoints=request.ik.model.seedJoints; endJoints[0]=.6;
        runtime.setRobotJointValues("robot",request.plan.jointNames,endJoints);
        blocked.plan.cartesianControlPoints.points[1].tcpPose=runtime.robot("robot")->instance->getLinkTransform("l5");
        blocked.plan.cartesianControlPoints.points[1].time=4;
        blocked.workpiece->transform.x=middlePose.translation().x()-.025;
        blocked.workpiece->transform.y=middlePose.translation().y()-.025;
        blocked.workpiece->transform.z=middlePose.translation().z()-.025;
        blocked.maximumTcpPositionDeviation=.15; blocked.maximumTcpOrientationDeviation=.3;
        for(double q:request.ik.model.seedJoints) {blocked.ik.lower.push_back(q-.1); blocked.ik.upper.push_back(q+.1);}
        blocked.ik.upper[0]=.61; blocked.ik.lower[0]=.19; blocked.ik.seedCount=1;
        const auto unrepaired=ProjectExternalTrajectoryEvaluator::evaluate(document,dir,blocked);
        check(!unrepaired.success,"Endpoint-solvable constrained IK branch can still have a colliding segment");
        blocked.optimizeAvoidance=true; blocked.optimizationIterations=2;
        const auto avoidance=ProjectExternalTrajectoryEvaluator::evaluate(document,dir,blocked);
        std::cout<<"BLOCKED REPAIR success="<<avoidance.success<<" retry="<<avoidance.retryWorkpiecePose<<'\n';
        check(avoidance.success && std::any_of(avoidance.diagnostics.begin(),avoidance.diagnostics.end(),
            [](const auto& d){return d.code=="avoidance_optimized";}),
            "Generic CDF repairs an interior collision and passes independent timed trajectory validation");
        ProjectCdfQpRepairOptions cancelledRepair; cancelledRepair.detectorIds={"check"}; cancelledRepair.cancelled=[] {return true;};
        const auto repairCancelled=ProjectCdfQpTrajectoryRepairService{}.repair(document,dir,"robot",request.plan.jointNames,
            evaluated.plan.trajectory,cancelledRepair);
        check(repairCancelled.cancelled && !repairCancelled.success,"Native CDF cancellation returns a structured result");
        search.maxDurationSeconds=1e-12;
        const auto timeout=ProjectExternalWorkpiecePlanner::plan(document,dir,relative,search);
        check(timeout.timedOut && !timeout.evaluation.cancelled && !timeout.evaluation.success,"Pose-search timeout is distinguished from user cancellation");
        auto bad=request; bad.minimumSingularValue=1e6;
        const auto rejected=ProjectExternalTrajectoryEvaluator::evaluate(document,dir,bad);
        check(!rejected.success && rejected.retryWorkpiecePose,"Singularity rejection returns pose search feedback");
        bad=request;
        bad.workpiece->transform.x=point.tcpPose.translation().x();
        bad.workpiece->transform.y=point.tcpPose.translation().y();
        bad.workpiece->transform.z=point.tcpPose.translation().z();
        const auto collisionRejected=ProjectExternalTrajectoryEvaluator::evaluate(document,dir,bad);
        check(!collisionRejected.success && collisionRejected.retryWorkpiecePose,"Colliding external workpiece rejects all endpoint candidates");
        auto pointSearch=bad;pointSearch.controlPointsOnly=true;pointSearch.independentPointsOnly=true;
        pointSearch.pointSearchAttempts=16;pointSearch.pointSearchSeconds=2;
        pointSearch.plan.cartesianControlPoints.points.resize(1);
        const auto searchedPoint=ProjectExternalTrajectoryEvaluator::evaluate(document,dir,pointSearch);
        check(!searchedPoint.pointSearchReports.empty(),"Colliding point receives an inner feedback search instead of one proposal");
        if(!searchedPoint.pointSearchReports.empty()) {
            const auto trace=nlohmann::json::parse(searchedPoint.pointSearchReports.front());
            check(trace.at("candidates_proposed").get<int>()>1 && trace.at("iterations_completed").get<int>()<=16 && trace.at("batch_size").get<int>()==64,
                "Point-local budget counts complete batches independently of candidates");
            const auto q=trace.at("orientation_delta_xyzw");
            const Eigen::Quaterniond delta(q[3].get<double>(),q[0].get<double>(),q[1].get<double>(),q[2].get<double>());
            check(Eigen::Quaterniond::Identity().angularDistance(delta)<=std::acos(-1.)/6+1e-9,
                "Measured improvement stays inside original 30-degree orientation bound");
        }
        for(int mode=2;mode<=3;++mode) {
            auto populationRequest=request;
            populationRequest.controlPointsOnly=true;populationRequest.independentPointsOnly=true;
            populationRequest.plan.cartesianControlPoints.points.resize(1);
            // Unreachable transition endpoint with a known reachable first exploration seed.
            // This exercises actual IK/collision, then the chosen optimizer, without mocks.
            populationRequest.plan.cartesianControlPoints.points[0].tcpPose.translation().x()+=3;
            populationRequest.pointTypes={2};populationRequest.transitionSearchRadius=4;
            populationRequest.pointSearchStartStrategy=mode;populationRequest.pointSearchPopulationStrategy=mode;
            populationRequest.pointSearchAttempts=3;populationRequest.pointSearchBatchSize=4;populationRequest.pointSearchSeconds=15;
            populationRequest.pointSearchInitialSeeds={{{0,0,0,0,-.75,0,0}}};
            const auto populationResult=ProjectExternalTrajectoryEvaluator::evaluate(document,dir,populationRequest);
            bool measured=false;
            std::cout<<"POPULATION_DIAGNOSTIC mode="<<mode<<" reports="<<populationResult.pointSearchReports.size()<<" diagnostics=";for(const auto& d:populationResult.diagnostics)std::cout<<d.code<<":"<<d.message<<";";std::cout<<"\n";
            if(!populationResult.pointSearchReports.empty()) {
                const auto trace=nlohmann::json::parse(populationResult.pointSearchReports.front());
                std::cout<<"POPULATION_TRACE "<<trace.dump()<<"\n";
                measured=trace.at("strategies").at("seed_pool").at("attempts").get<int>()==8 &&
                    trace.at("strategies").at(mode==2?"differential_evolution":"cma_es").at("attempts").get<int>()>=4 &&
                    trace.at("iterations_completed").get<int>()==3 && trace.at("solved").get<bool>();
            }
            check(measured,"Exploration continues alongside requested DE/CMA optimization through complete shared batches");
        }
        auto timedSearch=pointSearch;timedSearch.pointSearchSeconds=1e-12;
        const auto timedPoint=ProjectExternalTrajectoryEvaluator::evaluate(document,dir,timedSearch);
        check(!timedPoint.success && !timedPoint.cancelled && !timedPoint.pointSearchReports.empty(),
            "Point budget exhaustion is not a solved point or user cancellation");
        check(searchedPoint.continuousPaths.empty() && searchedPoint.plan.trajectory.points.empty(),
            "Point search never claims full-path or interpolation acceptance");
        auto spraySearch=pointSearch;
        spraySearch.sprayAxis=-Eigen::Vector3d::UnitZ();
        spraySearch.sprayDistances={0.1};
        const auto& sprayTcp=spraySearch.plan.cartesianControlPoints.points.front().tcpPose;
        spraySearch.sprayTargets={sprayTcp.translation()+0.1*sprayTcp.linear()*spraySearch.sprayAxis};
        const auto spraySearched=ProjectExternalTrajectoryEvaluator::evaluate(document,dir,spraySearch);
        check(!spraySearched.pointSearchReports.empty(),"Fixed-target spray search runs whole-robot IK and collision probes");
        auto transitionSearch=spraySearch;
        // Debug collision/IK batches must finish before this geometry assertion.
        transitionSearch.pointSearchSeconds=15;
        transitionSearch.pointTypes={2};transitionSearch.transitionSearchRadius=.2;
        transitionSearch.sprayTargets[0].x()+=1; // Irrelevant diagnostic anchor for non-spraying travel.
        for(int mode=1;mode<=3;++mode) {
            transitionSearch.pointSearchStartStrategy=mode;
            const auto freeResult=ProjectExternalTrajectoryEvaluator::evaluate(document,dir,transitionSearch);
            bool translated=false,bounded=true,wholeRobot=false;
            if(!freeResult.pointSearchReports.empty()) {
                const auto trace=nlohmann::json::parse(freeResult.pointSearchReports.front());
                check(!trace.at("fixed_spray_target").get<bool>() && trace.at("max_angle_deg").get<double>()==90,
                    "Transition releases fixed spray target and enforces the authorized 90-degree source angle limit");
                wholeRobot=trace.at("ik_trials").get<int>()>0;
                for(const auto& trial:trace.at("trials"))if(trial.contains("position_m")) {
                    const auto xyz=trial.at("position_m");
                    const Eigen::Vector3d position(xyz[0].get<double>(),xyz[1].get<double>(),xyz[2].get<double>());
                    const double distance=(position-sprayTcp.translation()).norm();
                    translated=translated || distance>1e-6;bounded=bounded && distance<=.2+1e-9;
                }
            }
            check(translated && bounded && wholeRobot,"Each transition population explores bounded XYZ using real IK and collision evaluation");
        }
        auto boxSearch=transitionSearch;
        boxSearch.transitionAxisRanges=Eigen::Vector3d(.05,.1,.1);
        const Eigen::Quaterniond boxRotation(Eigen::AngleAxisd(.7,Eigen::Vector3d::UnitZ()));
        boxSearch.transitionReferenceRotations={boxRotation};
        boxSearch.pointSearchStartStrategy=2;
        const auto boxResult=ProjectExternalTrajectoryEvaluator::evaluate(document,dir,boxSearch);
        bool boxBounded=!boxResult.pointSearchReports.empty();
        const auto boxTrace=boxBounded?nlohmann::json::parse(boxResult.pointSearchReports.front()):nlohmann::json::object();
        if(boxBounded)for(const auto& trial:boxTrace.at("trials"))if(trial.contains("position_m")) {
            const auto xyz=trial.at("position_m");
            const Eigen::Vector3d position(xyz[0].get<double>(),xyz[1].get<double>(),xyz[2].get<double>());
            const Eigen::Vector3d local=boxRotation.conjugate()*(position-sprayTcp.translation());
            boxBounded=boxBounded && (local.cwiseAbs().array()<=boxSearch.transitionAxisRanges.array()+1e-9).all();
        }
        check(boxBounded,"Transition population obeys anisotropic immutable source-local bounds");
        boxSearch.transitionCenters={sprayTcp.translation()-boxRotation*Eigen::Vector3d(.051,0,0)};
        const auto outsideBox=ProjectExternalTrajectoryEvaluator::evaluate(document,dir,boxSearch);
        check(!outsideBox.diagnostics.empty() && outsideBox.diagnostics.front().code=="transition_bounds","Source-local forward-axis violation fails closed");
        // Exercise JSON normalization, not just the evaluator's direct C++ request.
        auto userDocument=document;
        const double halfPi=std::acos(-1.)/2;
        userDocument.extensions.push_back({"rws.user_frame",1,nlohmann::json{{"x",.3},{"y",-.2},{"z",.1},{"roll",0},{"pitch",0},{"yaw",halfPi}}.dump()});
        Eigen::Isometry3d userWorld=Eigen::Isometry3d::Identity();
        userWorld.linear()=Eigen::AngleAxisd(halfPi,Eigen::Vector3d::UnitZ()).toRotationMatrix();userWorld.translation()=Eigen::Vector3d(.3,-.2,.1);
        const Eigen::Isometry3d localPose=userWorld.inverse()*point.tcpPose;
        const Eigen::Quaterniond localQ(localPose.linear());
        const Eigen::Vector3d localCenter=localPose.translation()-Eigen::Vector3d(0,.075,0);
        nlohmann::json userRequest={{"version",1},{"robot_id","robot"},{"joint_names",request.plan.jointNames},{"tcp_link","l5"},
            {"seed_joints_rad",request.ik.model.seedJoints},{"detector_ids",{"check"}},{"frame","user"},{"control_points_only",true},
            {"independent_points_only",true},{"return_candidates",true},{"transition_axis_ranges_mm",{50,100,100}},
            {"transition_reference_quaternions",{{0,0,0,1}}},{"points",nlohmann::json::array({{
                {"time_s",0},{"position_m",{localPose.translation().x(),localPose.translation().y(),localPose.translation().z()}},
                {"quaternion_xyzw",{localQ.x(),localQ.y(),localQ.z(),localQ.w()}},{"point_type",2},
                {"transition_center_m",{localCenter.x(),localCenter.y(),localCenter.z()}}}})}};
        userRequest["workpiece"]={{"id","part"},{"stl_path",(dir/"part.stl").generic_u8string()},{"mesh_scale_to_m",1.0},
            {"world_pose",{{"position_m",{10,0,0}},{"quaternion_xyzw",{0,0,0,1}}}}};
        const auto userReport=nlohmann::json::parse(runExternalPlanningJson(userDocument,dir,userRequest.dump(),dir));
        if(!userReport.contains("candidate_counts") || userReport["candidate_counts"].empty())std::cout<<"User JSON diagnostic: "<<userReport.dump()<<std::endl;
        check(userReport.contains("candidate_counts") && !userReport["candidate_counts"].empty(),"Rotated user-frame JSON accepts 75 mm on the 100 mm side axis");
        const Eigen::Vector3d invalidCenter=localPose.translation()-Eigen::Vector3d(.075,0,0);
        userRequest["points"][0]["transition_center_m"]={invalidCenter.x(),invalidCenter.y(),invalidCenter.z()};
        const auto invalidReport=nlohmann::json::parse(runExternalPlanningJson(userDocument,dir,userRequest.dump(),dir));
        check(!invalidReport["diagnostics"].empty() && invalidReport["diagnostics"][0]["code"]=="transition_bounds","Rotated user-frame JSON rejects 75 mm on the 50 mm forward axis");
        auto boundarySearch=transitionSearch;boundarySearch.pointTypes={1};
        const auto boundaryResult=ProjectExternalTrajectoryEvaluator::evaluate(document,dir,boundarySearch);
        check(!boundaryResult.diagnostics.empty() && boundaryResult.diagnostics.front().code=="spray_target_error",
            "Boundary cannot release fixed target even with transition settings present");
        auto invalidType=transitionSearch;invalidType.pointTypes={3};
        check(!ProjectExternalTrajectoryEvaluator::evaluate(document,dir,invalidType).success,"Unknown point type fails closed");
        auto outOfBounds=transitionSearch;outOfBounds.transitionCenters={sprayTcp.translation()+Eigen::Vector3d(1,0,0)};
        const auto boundsResult=ProjectExternalTrajectoryEvaluator::evaluate(document,dir,outOfBounds);
        check(!boundsResult.diagnostics.empty() && boundsResult.diagnostics.front().code=="transition_bounds","Source-anchored transition range cannot drift across rounds");
        auto invalidSpray=spraySearch;invalidSpray.sprayTargets[0].x()+=0.01;
        const auto invalidSprayResult=ProjectExternalTrajectoryEvaluator::evaluate(document,dir,invalidSpray);
        check(!invalidSprayResult.success && !invalidSprayResult.diagnostics.empty() && invalidSprayResult.diagnostics.front().code=="spray_target_error",
            "Moving surface target independently of source TCP fails closed");
        invalidSpray=spraySearch;invalidSpray.sprayDistances[0]=-0.1;
        check(!ProjectExternalTrajectoryEvaluator::evaluate(document,dir,invalidSpray).success,"Negative spray distance rejected");
        auto zeroSpray=spraySearch;zeroSpray.sprayDistances={0};
        zeroSpray.sprayTargets={zeroSpray.plan.cartesianControlPoints.points.front().tcpPose.translation()};
        const auto zeroSprayResult=ProjectExternalTrajectoryEvaluator::evaluate(document,dir,zeroSpray);
        check(!zeroSprayResult.pointSearchReports.empty(),"Zero spray distance is accepted and enters whole-robot validation");
        auto expandedSpray=spraySearch;expandedSpray.pointSearchMaxAngleDeg=70;
        expandedSpray.pointSearchMinDistances={0.08};expandedSpray.pointSearchMaxDistances={0.12};
        const auto expandedResult=ProjectExternalTrajectoryEvaluator::evaluate(document,dir,expandedSpray);
        check(!expandedResult.pointSearchReports.empty(),"Late spray search accepts explicit distance and angle bounds");
        if(!expandedResult.pointSearchReports.empty()) {
            const auto trace=nlohmann::json::parse(expandedResult.pointSearchReports.front());
            bool bounded=trace.at("spray_distance_mm").get<double>()>=80-1e-6 && trace.at("spray_distance_mm").get<double>()<=120+1e-6;
            for(const auto& trial:trace.at("trials"))if(trial.contains("spray_distance_mm"))bounded=bounded && trial.at("spray_distance_mm").get<double>()>=80-1e-6 && trial.at("spray_distance_mm").get<double>()<=120+1e-6 && trial.at("reference_angle_deg").get<double>()<=70+1e-6;
            check(bounded,"Every recorded late-search probe stays inside distance and angle limits");
            check(trace.at("spray_target_error_mm").is_null() || trace.at("spray_target_error_mm").get<double>()<=expandedSpray.maximumTcpPositionDeviation*1000,
                "Retained late-search robot FK still aims at fixed spray target");
        }
        auto badDistance=expandedSpray;badDistance.pointSearchMinDistances={0.11};
        check(!ProjectExternalTrajectoryEvaluator::evaluate(document,dir,badDistance).success,"Distance interval excluding current state rejected");
        auto finalSpray=expandedSpray;finalSpray.pointSearchMaxAngleDeg=80;
        finalSpray.pointSearchMinDistances={0.05};finalSpray.pointSearchMaxDistances={0.15};
        finalSpray.pointSearchAttempts=1;finalSpray.pointSearchSeconds=240;
        const auto finalSprayResult=ProjectExternalTrajectoryEvaluator::evaluate(document,dir,finalSpray);
        check(!finalSprayResult.pointSearchReports.empty(),"Round-21 bounds permit 80 degrees, 50 percent distance and long per-point budget");
        auto fullBudget=finalSpray;fullBudget.pointSearchAttempts=2048;fullBudget.pointSearchSeconds=1e-12;
        check(!ProjectExternalTrajectoryEvaluator::evaluate(document,dir,fullBudget).pointSearchReports.empty(),"2048-attempt budget accepted with immediate deadline cancellation");
        auto excessiveAngle=finalSpray;excessiveAngle.pointSearchMaxAngleDeg=80.1;
        check(!ProjectExternalTrajectoryEvaluator::evaluate(document,dir,excessiveAngle).success,"Expanded angle limit cannot exceed 80 degrees");
        auto spent=pointSearch;spent.pointSearchAttemptLimits={0};
        check(ProjectExternalTrajectoryEvaluator::evaluate(document,dir,spent).pointSearchReports.empty(),"Exhausted cumulative point budget blocks all population searches");
        auto excess=pointSearch;excess.pointSearchAttempts=2049;
        check(!ProjectExternalTrajectoryEvaluator::evaluate(document,dir,excess).success,"Per-point attempts above 2048 fail closed");
        auto invalidBudget=pointSearch;invalidBudget.pointSearchAttempts=100000;
        check(!ProjectExternalTrajectoryEvaluator::evaluate(document,dir,invalidBudget).success,"Invalid point-search budget fails closed");
        auto invalidReference=pointSearch;invalidReference.pointSearchReferenceDelta={Eigen::Quaterniond(2,0,0,0)};
        check(!ProjectExternalTrajectoryEvaluator::evaluate(document,dir,invalidReference).success,"Invalid orientation reference cannot relax source bounds");
        auto safeSearch=request;safeSearch.controlPointsOnly=true;safeSearch.independentPointsOnly=true;safeSearch.pointSearchAttempts=16;
        const auto skippedSafe=ProjectExternalTrajectoryEvaluator::evaluate(document,dir,safeSearch);
        check(skippedSafe.success && skippedSafe.pointSearchReports.empty(),"Already valid points are not perturbed by local search");
        bad=request; bad.maxJointVelocities={1};
        const auto invalidVelocity=ProjectExternalTrajectoryEvaluator::evaluate(document,dir,bad);
        check(!invalidVelocity.success && !invalidVelocity.retryWorkpiecePose,"Malformed velocity limits are input errors, not pose search failures");
        bad=request; bad.tcpLinkName="missing";
        check(!ProjectExternalTrajectoryEvaluator::evaluate(document,dir,bad).success,"Unknown TCP fails closed");
        bad=request; bad.plan.cartesianControlPoints.points[1].time=0;
        check(!ProjectExternalTrajectoryEvaluator::evaluate(document,dir,bad).success,"Non-increasing timestamps rejected");
        bad=request; bad.cancelled=[] { return true; };
        const auto cancelled=ProjectExternalTrajectoryEvaluator::evaluate(document,dir,bad);
        check(cancelled.cancelled && !cancelled.retryWorkpiecePose,"Cancellation is not reported as unreachable");
        // Endpoints coincide geometrically, but an explicitly requested full turn hits the part.
        {
            std::ofstream continuous(dir/"continuous.urdf");
            continuous<<"<robot name='turn'><link name='base'/><link name='arm'><collision><origin xyz='1 0 0'/>"
                "<geometry><box size='0.1 0.1 0.1'/></geometry></collision></link>"
                "<joint name='turn' type='continuous'><parent link='base'/><child link='arm'/>"
                "<axis xyz='0 0 1'/><limit effort='100' velocity='2'/></joint></robot>";
        }
        auto turnDocument=document;
        turnDocument.robots.front().sourcePath=(dir/"continuous.urdf").generic_u8string();
        part.transform.x=-1; turnDocument.objects={part};
        ProjectPlanningRequest turnRequest; turnRequest.robotId="robot"; turnRequest.jointNames={"turn"}; turnRequest.collisionDetectorIds={"check"};
        std::string error;
        auto turnScene=ProjectPlanningSceneBuilder::build(turnDocument,dir,turnRequest,&error);
        check(bool(turnScene),"Continuous-axis collision fixture builds");
        if(turnScene) {
            MotionValidationOptions options; options.maxJointStep=.02;
            check(turnScene->validateMotion({0},{6.283185307179586},options).valid,"Legacy shortest arc preserves endpoint planner semantics");
            options.preserveJointTurns=true;
            check(!turnScene->validateMotion({0},{6.283185307179586},options).valid,"Unwrapped full-turn validation detects intermediate collision");
            options.maxSamples=2;
            check(turnScene->validateMotion({0},{1},options).diagnosticCode=="motion_sample_budget","Oversized sampling fails closed");
            detail::CdfQueryBatch batch(*turnScene,turnDocument,dir,turnRequest,1,true);
            options={}; options.maxJointStep=.02;
            check(batch.motions({{0},{6.283185307179586}},options)[0].valid,"Cache shortest-arc result");
            options.preserveJointTurns=true;
            check(!batch.motions({{0},{6.283185307179586}},options)[0].valid,"Turn-preserving query cannot reuse shortest-arc cache");
        }
    }
    {
        auto toolDocument=document;
        toolDocument.objects.push_back(part);
        simulation_project::RobotMountDesc mount;
        mount.id="test_mount"; mount.robotId="robot"; mount.linkName="l5";
        toolDocument.robotMounts.push_back(mount);
        simulation_project::AttachmentAssetDesc asset;
        asset.id="test_asset"; asset.visualPath=(dir/"part.stl").generic_u8string();
        toolDocument.attachmentAssets.push_back(asset);
        simulation_project::MountedAttachmentDesc tool;
        tool.id="test_tool"; tool.mountFrameId=mount.id; tool.assetId=asset.id;
        toolDocument.mountedAttachments.push_back(tool);
        auto& selected=toolDocument.collision.selectionSets.front().members;
        selected.clear(); simulation_project::CollisionSelectionSetMemberDesc toolMember;
        toolMember.attachmentId=tool.id; selected.push_back(toolMember);
        ProjectPlanningRequest toolPlan; toolPlan.robotId="robot";
        toolPlan.jointNames=request.plan.jointNames; toolPlan.collisionDetectorIds={"check"};
        std::string error;
        auto scene=ProjectPlanningSceneBuilder::build(toolDocument,dir,toolPlan,&error);
        check(bool(scene),"Tool-only detector includes its resolved owning planning robot");
        if(scene) {
            auto q=request.ik.model.seedJoints;
            scene->setState(q);
            const auto before=scene->attachmentWorldTransform(tool.id).translation().eval();
            q[0]+=.5; scene->setState(q);
            check((scene->attachmentWorldTransform(tool.id).translation()-before).norm()>1e-3,
                "Selected tool geometry follows planning joints");
        }
        auto other=toolDocument.robots.front(); other.id="other_robot";
        toolDocument.robots.push_back(other);
        toolDocument.robotMounts.front().robotId=other.id;
        check(!ProjectPlanningSceneBuilder::build(toolDocument,dir,toolPlan,&error),
            "Tool owned by a different robot does not satisfy planning coverage");
        toolDocument.robotMounts.front().robotId="robot";
        toolDocument.mountedAttachments.front().enabled=false;
        check(!ProjectPlanningSceneBuilder::build(toolDocument,dir,toolPlan,&error),
            "Disabled tool does not satisfy planning coverage");
    }
    std::filesystem::remove_all(dir);
    return failures?1:0;
}
