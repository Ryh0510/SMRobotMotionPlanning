#include <NativePlanning/MotionPlanningCore/ModelJointCoupling.h>
#include <NativePlanning/ProjectMotionPlanning/ProjectMotionPlanning.h>
#include <RobotIO/IRobotLoader.h>
#include <RobotInstance/RobotInstance.h>
#include <nlohmann/json.hpp>
#include <atomic>
#include <chrono>
#include <fstream>
#include <iostream>
#include <thread>

using rws_native_planning::ModelJointCoupling;
using nlohmann::json;
int main()
{
    int failed=0;
    const auto check=[&](bool ok,const char* what){std::cout<<(ok?"PASS ":"FAIL ")<<what<<'\n';if(!ok)++failed;};
    const auto dir=std::filesystem::temp_directory_path()/std::filesystem::path("rws-coupling-"+
        std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
    std::filesystem::create_directories(dir);
    const auto path=dir/"model.urdf";
    std::ofstream(path)<<"<robot name='coupling_test'><link name='base'/><link name='a'/><link name='b'><collision><origin xyz='0 0 0.3'/><geometry><sphere radius='0.03'/></geometry></collision></link>"
        "<joint name='a' type='revolute'><parent link='base'/><child link='a'/><axis xyz='0 1 0'/>"
        "<origin xyz='0 0 0.5'/><limit lower='-1' upper='1' effort='1' velocity='1'/></joint>"
        "<joint name='b' type='revolute'><parent link='a'/><child link='b'/><axis xyz='0 -1 0'/>"
        "<origin xyz='0 0 0.8'/><limit lower='-1' upper='1' effort='1' velocity='1'/></joint></robot>";
    auto models=IRobotLoader::get_robots(RobotType::URDFRobot,path.u8string());
    if(models.size()!=1)return 2;
    auto& model=models.front();
    auto reference=model;
    robotinstance::RobotInstance normal(model), expected(reference);
    normal.setJoints({.3,.4});normal.update();const auto unchanged=normal.getLinkTransform("b");
    check(!ModelJointCoupling::load(model,path),"No definition means no coupling");
    ModelJointCoupling::update(normal);
    check(normal.getLinkTransform("b").isApprox(unchanged,1e-12),"Unconfigured model keeps original FK");
    json definition={{"schema",1},{"model_name",model.name},{"units","radians"},
        {"coordinate_convention","test_controller_v1"},{"expected_joints",json::array()},
        {"chain_joints",json::array({{{"joint","b"},{"controller_terms",{{"a",1.0},{"b",1.0}}},{"offset_rad",0.0}}})}};
    for(const auto& joint:model.joints) {
        definition["expected_joints"].push_back({{"name",joint.name},{"parent",joint.parent},{"child",joint.child},
            {"axis",{joint.axis_local.x(),joint.axis_local.y(),joint.axis_local.z()}},
            {"origin_xyz_m",{joint.T_parent_joint.translation().x(),joint.T_parent_joint.translation().y(),joint.T_parent_joint.translation().z()}},
            {"origin_rpy_rad",{0,0,0}}});
    }
    auto sidecar=path;sidecar+=".joint-coupling.json";
    const auto write=[&](const json& value){std::ofstream(sidecar)<<value.dump(2);};
    write(definition);auto coupling=ModelJointCoupling::load(model,path);
    check(bool(coupling),"Explicit model definition loads");
    for(const auto q:std::vector<std::vector<double>>{{0,0},{.3,.4},{-.6,.9},{.8,.8}}) {
        normal.setJoints(q);ModelJointCoupling::update(normal);
        expected.setJoints({q[0],q[0]+q[1]});expected.update();
        check(normal.getLinkTransform("a").isApprox(expected.getLinkTransform("a"),1e-12) &&
            normal.getLinkTransform("b").isApprox(expected.getLinkTransform("b"),1e-12),"Coupled FK updates all links without clamping chain angle");
        check(normal.getState().q==q,"Public state remains controller coordinates");
        const auto back=coupling->controllerCoordinates(coupling->chainCoordinates(q));
        check((Eigen::Map<const Eigen::VectorXd>(back.data(),back.size())-Eigen::Map<const Eigen::VectorXd>(q.data(),q.size())).norm()<1e-12,"Coordinate mapping is invertible");
    }
    auto snapshot=model;auto snapshotBinding=ModelJointCoupling::copyBinding(model,snapshot);
    coupling.reset();
    check(!ModelJointCoupling::binding(model) && bool(ModelJointCoupling::binding(snapshot)),"Snapshot retains its own binding without prolonging destroyed source registration");
    robotinstance::RobotInstance independent(snapshot);independent.setJoints({.2,.3});ModelJointCoupling::update(independent);
    expected.setJoints({.2,.5});expected.update();
    check(independent.getLinkTransform("b").isApprox(expected.getLinkTransform("b"),1e-12),"Independent FK snapshot keeps coupling");
    std::atomic<bool> parallelOk{true};std::vector<std::thread> threads;
    for(int k=0;k<4;++k)threads.emplace_back([&] {
        robotinstance::RobotInstance instance(snapshot);
        for(int i=0;i<100;++i){instance.setJoints({.2,.3});ModelJointCoupling::update(instance);if(!instance.getLinkTransform("b").isApprox(expected.getLinkTransform("b"),1e-12))parallelOk=false;}
    });
    for(auto& thread:threads)thread.join();check(parallelOk,"Independent robot states safely share a read-only model definition");
    const auto reject=[&](json value,const char* message){write(value);bool rejected=false;try{auto loaded=ModelJointCoupling::load(model,path);}catch(const std::exception&){rejected=true;}check(rejected,message);};
    auto bad=definition;bad["chain_joints"][0]["controller_terms"]={{"missing",1}};reject(bad,"Unknown joint fails closed");
    bad=definition;bad["chain_joints"].push_back(bad["chain_joints"][0]);reject(bad,"Duplicate coupling target rejected");
    bad=definition;bad["chain_joints"][0]["controller_terms"]={{"a",1}};reject(bad,"Singular mapping rejected");
    bad=definition;bad["expected_joints"][0]["axis"]={1,0,0};reject(bad,"Model axis mismatch rejected");
    bad=definition;bad["model_name"]="other";reject(bad,"Different robot model rejected");
    bad=definition;bad["units"]="degrees";reject(bad,"Undeclared unit conversion rejected");
    bad=definition;bad["expected_joints"].erase(bad["expected_joints"].begin());reject(bad,"Incomplete joint contract rejected");
    write(definition);coupling=ModelJointCoupling::load(model,path);
    bad=definition;bad["chain_joints"][0]["offset_rad"]=.1;reject(bad,"Live model convention cannot be silently changed");
    {
        auto other=model;
        auto signedDefinition=definition;signedDefinition["chain_joints"][0]["controller_terms"]={{"a",-1},{"b",1}};signedDefinition["chain_joints"][0]["offset_rad"]=.1;
        write(signedDefinition);auto signedBinding=ModelJointCoupling::load(other,path);
        const auto q=signedBinding->chainCoordinates({.2,.3});
        check(std::abs(q[0]-.2)<1e-12 && std::abs(q[1]-.2)<1e-12,"Generic definition supports signed coefficients and zero offsets");
        const auto required=dir/"required.urdf";
        std::ifstream source(path);std::string xml((std::istreambuf_iterator<char>(source)),{});
        xml.insert(xml.find("</robot>"),"<rws_joint_coupling schema='1' definition='required.urdf.joint-coupling.json'/>");
        std::ofstream(required)<<xml;
        bool rejected=false;try{auto value=ModelJointCoupling::load(other,required);}catch(const std::exception&){rejected=true;}
        check(rejected,"Missing required model definition cannot fall back to serial FK");
    }
    write(definition);
    {
        // The obstacle is at the coupled link's collision geometry, away from
        // the serial pose. This catches a display-only or export-only fix.
        expected.setJoints({.6,.6});expected.update();
        const Eigen::Vector3d contact=expected.getLinkTransform("b")*Eigen::Vector3d(0,0,.3);
        std::ofstream(dir/"obstacle.urdf")<<"<robot name='obstacle'><link name='root'><collision><geometry><sphere radius='0.03'/></geometry></collision></link></robot>";
        simulation_project::ProjectDocument document;
        simulation_project::RobotDesc moving;moving.id="moving";moving.sourceType="urdf";moving.sourcePath=path.u8string();
        simulation_project::RobotDesc obstacle;obstacle.id="obstacle";obstacle.sourceType="urdf";obstacle.sourcePath=(dir/"obstacle.urdf").u8string();
        obstacle.baseTransform.x=contact.x();obstacle.baseTransform.y=contact.y();obstacle.baseTransform.z=contact.z();
        document.robots={moving,obstacle};
        simulation_project::CollisionSelectionSetDesc a,b;a.id="moving_set";b.id="obstacle_set";
        simulation_project::CollisionSelectionSetMemberDesc member;member.robotId="moving";member.linkName="b";a.members.push_back(member);
        member={};member.robotId="obstacle";member.linkName="root";b.members.push_back(member);
        document.collision.selectionSets={a,b};
        simulation_project::CollisionDetectorDesc detector;detector.id="pair";detector.type="SelectedObjects";detector.queryPolicy="BetweenSets";detector.selectionSetAId=a.id;detector.selectionSetBId=b.id;document.collision.detectors={detector};
        rws_native_planning::ProjectPlanningRequest request;request.robotId="moving";request.jointNames={"a","b"};request.collisionDetectorIds={"pair"};
        std::string error;auto scene=rws_native_planning::ProjectPlanningSceneBuilder::build(document,dir,request,&error);
        check(bool(scene),"Headless planning scene loads model coupling");if(!scene)std::cerr<<error<<'\n';
        if(scene) {
            check(!scene->validateState({.6,0}).valid,"Collision uses coupled full-link poses");
            check(scene->linkWorldTransform("b").isApprox(expected.getLinkTransform("b"),1e-12),"Collision scene link pose agrees with coupled FK");
            check(scene->simulationRuntime().robot("moving")->instance->getState().q==std::vector<double>({.6,0}),"Collision replay retains controller joint values");
            check(scene->validateState({0,0}).valid,"Moving away clears the real collision");
        }
        std::filesystem::copy_file(path,dir/"serial.urdf");document.robots[0].sourcePath=(dir/"serial.urdf").u8string();
        auto serial=rws_native_planning::ProjectPlanningSceneBuilder::build(document,dir,request,&error);
        check(serial && serial->validateState({.6,0}).valid,"Same unconfigured model keeps serial collision behavior");
    }
    std::filesystem::remove_all(dir);
    return failed?1:0;
}
