#include <NativePlanning/MotionPlanningCore/ModelTcpJacobian.h>
#include <NativePlanning/ProjectMotionPlanning/TrajectoryInverseKinematics.h>
#include <RobotIO/IRobotLoader.h>
#include <nlohmann/json.hpp>
#include <algorithm>
#include <chrono>
#include <fstream>
#include <iostream>
#include <random>

using namespace rws_native_planning;
using json=nlohmann::json;
using Clock=std::chrono::steady_clock;
using Matrix=Eigen::Matrix<double,6,6>;
static double ms(Clock::time_point start) {return std::chrono::duration<double,std::milli>(Clock::now()-start).count();}
static Eigen::Matrix<double,6,1> error(const Eigen::Isometry3d& a,const Eigen::Isometry3d& b) {
    Eigen::Matrix<double,6,1> e;e.head<3>()=b.translation()-a.translation();
    Eigen::AngleAxisd r(b.linear()*a.linear().transpose());e.tail<3>()=r.axis()*r.angle();return e;
}
static double median(std::vector<double> values) {std::sort(values.begin(),values.end());return values[values.size()/2];}

int run(const std::filesystem::path& path,const std::filesystem::path& output) {
    auto models=IRobotLoader::get_robots(RobotType::URDFRobot,std::filesystem::absolute(path).u8string());
    if(models.size()!=1)throw std::runtime_error("Expected one robot model");
    auto& model=models.front();const auto binding=ModelJointCoupling::load(model,std::filesystem::absolute(path));
    robotinstance::RobotInstance instance(model,"ik-speed-benchmark");
    Eigen::Isometry3d base=Eigen::Isometry3d::Identity();
    base.linear()=(Eigen::AngleAxisd(.37,Eigen::Vector3d::UnitZ())*Eigen::AngleAxisd(-.21,Eigen::Vector3d::UnitX())).toRotationMatrix();
    base.translation()=Eigen::Vector3d(.3,-.2,.5);instance.setBaseTransform(base);
    const std::string tcp=model.linkNameToIndex.count("tool0")?"tool0":model.joints.back().child;
    Eigen::Isometry3d tool=Eigen::Isometry3d::Identity();tool.translation()=Eigen::Vector3d(.08,-.04,.24);
    tool.linear()=Eigen::AngleAxisd(.23,Eigen::Vector3d::UnitY()).toRotationMatrix();
    CartesianMultiIkOptions options;
    for(const auto& joint:model.joints)if(joint.dofIndex>=0) {
        options.model.jointNames.push_back(joint.name);
        options.lower.push_back(joint.hasPositionLimits?joint.lowerPositionLimit:-3.14);
        options.upper.push_back(joint.hasPositionLimits?joint.upperPositionLimit:3.14);
    }
    if(options.lower.size()!=6)throw std::runtime_error("Benchmark requires six revolute DOFs");
    // Keep model DOF order explicit, independent of input file joint ordering.
    std::sort(options.model.jointNames.begin(),options.model.jointNames.end(),[&](const auto& a,const auto& b){return model.joints[model.jointNameToIndex.at(a)].dofIndex<model.joints[model.jointNameToIndex.at(b)].dofIndex;});
    options.lower.clear();options.upper.clear();
    for(const auto& name:options.model.jointNames) {const auto& j=model.joints[model.jointNameToIndex.at(name)];options.lower.push_back(j.hasPositionLimits?j.lowerPositionLimit:-3.14);options.upper.push_back(j.hasPositionLimits?j.upperPositionLimit:3.14);}
    std::size_t fkCalls=0,jacCalls=0;
    const auto fk=[&](const std::vector<double>& q)->Eigen::Isometry3d {
        ++fkCalls;instance.setJoints(q);ModelJointCoupling::update(instance);return instance.getLinkTransform(tcp)*tool;
    };
    options.model.worldForwardKinematics=fk;
    const ModelTcpJacobian geometric(instance,options.model.jointNames,tcp);
    if(!geometric.supported())throw std::runtime_error("Model geometric Jacobian unsupported");
    const auto jac=[&](const auto& q,const auto& pose,Matrix& matrix){++jacCalls;return geometric.evaluate(q,pose,matrix);};
    std::mt19937 rng(20261023);std::uniform_real_distribution<double> unit(.2,.8),near(-.06,.06);
    std::vector<std::vector<double>> targets,seeds;
    std::vector<Eigen::Isometry3d> poses;
    for(int i=0;i<64;++i) {
        std::vector<double> q(6),seed(6);
        for(int j=0;j<6;++j){q[j]=options.lower[j]+unit(rng)*(options.upper[j]-options.lower[j]);seed[j]=std::clamp(q[j]+near(rng),options.lower[j],options.upper[j]);}
        targets.push_back(q);seeds.push_back(seed);poses.push_back(fk(q));
    }
    double jacError=0;
    for(int i=0;i<64;++i) {
        const auto current=fk(targets[i]);Matrix analytical;
        if(!jac(targets[i],current,analytical))throw std::runtime_error("Geometric Jacobian failed");
        for(int c=0;c<6;++c) {
            auto plus=targets[i],minus=targets[i];plus[c]+=1e-6;minus[c]-=1e-6;
            const auto p=fk(plus),m=fk(minus);
            jacError=std::max(jacError,(error(m,p)/(2e-6)-analytical.col(c)).cwiseAbs().maxCoeff());
        }
    }
    bool okay=jacError<2e-7;
    auto duplicateNames=options.model.jointNames;duplicateNames[1]=duplicateNames[0];
    const bool unsupportedRejected=!ModelTcpJacobian(instance,duplicateNames,tcp).supported() &&
        !ModelTcpJacobian(instance,options.model.jointNames,"missing_tcp").supported();
    Matrix unused;const auto testPose=fk(targets.front());auto different=targets.front();different[0]+=.1;
    const bool staleRejected=!geometric.evaluate(different,testPose,unused);
    StoredMotionPlan fallbackPlan;fallbackPlan.cartesianControlPoints.points.resize(1);
    fallbackPlan.cartesianControlPoints.points[0].tcpPose=poses.front();
    options.preferredJoints={seeds.front()};options.seedCount=1;
    options.model.worldGeometricJacobian=[](const auto&,const auto&,auto&){return false;};
    const bool fallbackPassed=ProjectTrajectoryInverseKinematics::solveAllCartesianControlPoints(fallbackPlan,options).success;
    okay &= unsupportedRejected && staleRejected && fallbackPassed;
    json report={{"model",model.name},{"coupled",bool(binding)},{"model_path",std::filesystem::absolute(path).u8string()},
        {"samples",64},{"repeats",5},{"position_tolerance_m",options.positionTolerance},{"orientation_tolerance_rad",options.orientationTolerance},
        {"jacobian_max_abs_error",jacError},{"base_rotated",true},{"tcp_offset_m",.24},
        {"unsupported_rejected",unsupportedRejected},{"stale_state_rejected",staleRejected},{"finite_difference_fallback_passed",fallbackPassed},
        {"eigen_vectorization",bool(EIGEN_MAX_ALIGN_BYTES>0)},{"eigen_max_align_bytes",EIGEN_MAX_ALIGN_BYTES},
        {"cases",json::array()}};
    for(bool global:{false,true}) {
        std::array<std::vector<double>,2> timings;
        std::array<std::size_t,2> counts{},jcounts{};
        std::array<int,2> passes{},truncated{};
        std::array<double,2> maxPosition{},maxOrientation{};
        json rows=json::array();
        // Warm both code paths, then alternate order to reduce thermal/order bias.
        for(int repeat=-1;repeat<5;++repeat)for(int slot=0;slot<2;++slot) {
            const int mode=(slot+(std::max(0,repeat)%2))%2;
            options.model.worldGeometricJacobian=mode?decltype(options.model.worldGeometricJacobian)(jac):decltype(options.model.worldGeometricJacobian){};
            options.seedCount=global?16:1;options.maxIterations=160;options.maxCandidatesPerPoint=512;
            fkCalls=jacCalls=0;int solved=0,cut=0;double pe=0,oe=0;
            const auto started=Clock::now();
            for(int i=0;i<64;++i) {
                StoredMotionPlan plan;plan.jointNames=options.model.jointNames;
                plan.cartesianControlPoints.points.resize(1);plan.cartesianControlPoints.points[0].tcpPose=poses[i];
                options.model.seedJoints=global?std::vector<double>(6,0):seeds[i];
                options.preferredJoints=global?std::vector<std::vector<double>>{}:std::vector<std::vector<double>>{seeds[i]};
                auto result=ProjectTrajectoryInverseKinematics::solveAllCartesianControlPoints(plan,options);
                if(result.success)++solved;
                for(const auto& layer:result.layers) {
                    if(layer.truncated)++cut;
                    for(const auto& candidate:layer.candidates) {
                        // Independent residual replay; don't trust solver-provided residual fields.
                        const auto e=error(fk(candidate.joints),poses[i]);
                        pe=std::max(pe,e.head<3>().norm());oe=std::max(oe,e.tail<3>().norm());
                        for(int j=0;j<6;++j)if(candidate.joints[j]<options.lower[j] || candidate.joints[j]>options.upper[j])okay=false;
                    }
                }
            }
            const double duration=ms(started);
            if(repeat>=0) {
                timings[mode].push_back(duration);counts[mode]+=fkCalls;jcounts[mode]+=jacCalls;
                passes[mode]+=solved;truncated[mode]+=cut;maxPosition[mode]=std::max(maxPosition[mode],pe);maxOrientation[mode]=std::max(maxOrientation[mode],oe);
                rows.push_back({{"repeat",repeat},{"mode",mode?"geometric":"finite_difference_reference"},{"ms",duration},{"solved",solved},{"fk_calls",fkCalls},{"jacobian_calls",jacCalls},{"truncated",cut}});
            }
        }
        const double baseline=median(timings[0]),optimized=median(timings[1]);
        const bool valid=passes[1]>=passes[0] && maxPosition[1]<=options.positionTolerance && maxOrientation[1]<=options.orientationTolerance && truncated[1]==0;
        okay &= valid;
        report["cases"].push_back({{"name",global?"multi_start_16":"local_warm_start"},{"reference_median_ms",baseline},{"optimized_median_ms",optimized},
            {"speedup",baseline/optimized},{"time_reduction_percent",100*(1-optimized/baseline)},
            {"reference_solved",passes[0]},{"optimized_solved",passes[1]},{"reference_fk_calls",counts[0]},{"optimized_fk_calls",counts[1]},
            {"reference_truncated",truncated[0]},{"optimized_truncated",truncated[1]},
            {"reference_max_position_error_m",maxPosition[0]},{"reference_max_orientation_error_rad",maxOrientation[0]},
            {"max_position_error_m",maxPosition[1]},{"max_orientation_error_rad",maxOrientation[1]},{"valid",valid},{"measurements",rows}});
    }
    // Cancellation remains authoritative with the accelerated callback installed.
    options.cancelled=[](){return true;};StoredMotionPlan cancelledPlan;cancelledPlan.cartesianControlPoints.points.resize(1);
    report["stop_respected"]=ProjectTrajectoryInverseKinematics::solveAllCartesianControlPoints(cancelledPlan,options).cancelled;
    okay &= report["stop_respected"].get<bool>();report["passed"]=okay;
    std::ofstream(output)<<report.dump(2)<<'\n';std::cout<<report.dump(2)<<'\n';return okay?0:1;
}
#ifdef _WIN32
int wmain(int argc,wchar_t** argv) {
#else
int main(int argc,char** argv) {
#endif
    if(argc!=3)return 2;
    try{return run(std::filesystem::path(argv[1]),std::filesystem::path(argv[2]));}
    catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}
}
