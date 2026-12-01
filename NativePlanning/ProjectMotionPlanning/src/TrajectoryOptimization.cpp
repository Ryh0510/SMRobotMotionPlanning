#include <NativePlanning/ProjectMotionPlanning/TrajectoryOptimization.h>
#include <NativePlanning/ProjectMotionPlanning/ExternalPlanningJson.h>
#include <NativePlanning/ProjectMotionPlanning/ProjectMotionPlanning.h>
#include <NativePlanning/ProjectMotionPlanning/LayeredIkGraph.h>
#include <NativePlanning/ProjectMotionPlanning/TrajectoryQuality.h>
#include <SimulationProject/ProjectIo.h>
#include "TrajectoryOptimizationPolicy.h"
#include "CollisionPoseSelection.h"
#include "CandidatePosePool.h"
#include "SinglePointSeedGrid.h"
#include "CdfQueryBatch.h"
#include "CollisionWorkerBudget.h"
#include "FanucBranchFilter.h"
#include "PlanningArchiveCommit.h"
#include <nlohmann/json.hpp>
#include <Eigen/SVD>
#include <Eigen/SparseCholesky>
#include <fstream>
#include <chrono>
#include <numeric>
#include <optional>
#include <set>
#ifdef _WIN32
#include <windows.h>
#endif

namespace rws_native_planning {
namespace {
using J=nlohmann::json;
using Clock=std::chrono::steady_clock;
Eigen::Vector3d vec(const J& a) {return {a.at(0).get<double>(),a.at(1).get<double>(),a.at(2).get<double>()};}
Eigen::Quaterniond quat(const J& p) {const auto& a=p.at("quaternion_xyzw");return Eigen::Quaterniond(a.at(3).get<double>(),a.at(0).get<double>(),a.at(1).get<double>(),a.at(2).get<double>()).normalized();}
J xyz(const Eigen::Vector3d& v) {return J::array({v.x(),v.y(),v.z()});}
void rotation(J& p,const Eigen::Quaterniond& q) {p["quaternion_xyzw"]={q.x(),q.y(),q.z(),q.w()};}
void atomicJson(const std::filesystem::path& path,const J& value,const std::function<bool()>& cancelled) {
    auto temp=path;temp+=".tmp";
    {std::ofstream out(temp,std::ios::binary);if(!out || !(out<<value))throw std::runtime_error("Cannot write optimization archive");}
    detail::commitPlanningArchive(temp,path,cancelled);
}
J interpolate(const J& a,const J& b,double f) {
    J p=a;p["position_m"]=xyz((1-f)*vec(a.at("position_m"))+f*vec(b.at("position_m")));
    rotation(p,quat(a).slerp(f,quat(b)));
    p["time_s"]=(1-f)*a.at("time_s").get<double>()+f*b.at("time_s").get<double>();
    p.erase("robot_solution");p.erase("spray"); // Interiors have endpoint-defined TCP semantics, not invented surface targets.
    return p;
}
bool samePose(const J& a,const J& b) {
    return (vec(a.at("position_m"))-vec(b.at("position_m"))).norm()<1e-7 && quat(a).angularDistance(quat(b))<1e-7;
}
struct Node {std::size_t pose;J c;};
using Nodes=std::vector<std::vector<Node>>;

struct Optimizer {
    const simulation_project::ProjectDocument& document;
    std::filesystem::path base,output;
    J request,archive,execution={{"gpu_calls",0},{"gpu_seeds",0},{"gpu_max_batch",0},{"openmp_workers",0},{"gpu_ik_seconds",0.},{"openmp_collision_seconds",0.}};
    std::function<bool()> cancelled;
    std::function<void(const std::string&)> progress;
    std::unique_ptr<ProjectPlanningSceneSnapshot> scene;
    std::unique_ptr<detail::CdfQueryBatch> collision;
    Eigen::Isometry3d tcp=Eigen::Isometry3d::Identity(),input=Eigen::Isometry3d::Identity();
    std::string link;
    std::vector<JointBound> bounds;
    std::set<std::string> blockedEdges;
    std::size_t failedSample=0,failedEdge=0;
    std::vector<double> currentJoints;
    std::string lockedBranch;
    std::string edgeKey(std::size_t i,const std::vector<double>& a,const std::vector<double>& b) const {return J::array({i,a,b}).dump();}
    void check() {if(cancelled && cancelled())throw std::runtime_error("Optimization cancelled");}
    void stage(const char* s) {check();if(progress)progress(J{{"type","trajectory_optimization_progress"},{"stage",s}}.dump());}
    J evaluate(J q,bool requireGpu=true) {
        check();q.erase("one_click_optimization");q.erase("collision_workflow");q.erase("candidate_layers");q.erase("pose_search");
        q["native_gpu_ik"]=true;q["control_points_only"]=true;q["independent_points_only"]=true;
        q["turn_planning_complete_input"]=false;q["return_candidates"]=true;q["compact_transport"]=false;
        q["optimize_avoidance"]=false;q["point_search_attempts"]=0;q["point_search_iterations"]=0;
        q["interior_path_policy"]="surface_required";q["ik_cached_candidates_only"]=false;
        for(const auto* k:{"cached_ik_candidates","validate_joint_points","preferred_ik_joints","ik_neighbour_seeds","ik_expand_branch_points","required_fanuc_configuration","turn_segment_starts"})q.erase(k);
        for(const auto* k:{"point_search_previous_joints","point_search_next_joints","point_search_source_indices","point_search_original_distances_m","point_search_initial_seeds","point_search_attempt_limits","point_search_reference_delta","point_search_batch_size","native_interval_scan","collision_genetic_3600","interior_probe","interior_probe_reports"})q.erase(k);
        if(!q.value("sparse_collision_only",false))for(const auto* k:{"point_search_min_distances_m","point_search_max_distances_m","point_search_maximum_clearances_m"})q.erase(k);
        if(!lockedBranch.empty())q["required_fanuc_configuration"]=lockedBranch;
        q["native_all_configurations_batch"]=!q.value("sparse_collision_only",false);
        // These are explicit TCP pose batches. Keep source spray metadata in the
        // archive; spherical coverage alone consumes target/axis search inputs.
        if(!q.value("sparse_collision_only",false))for(auto& p:q["points"])p.erase("spray");
        std::size_t calls=0;
        const auto events=[&](const std::string& s) {
            J e=J::parse(s,nullptr,false);if(e.is_discarded() || !e.is_object())return;
            const auto t=e.value("type",std::string());
            if(progress && (lockedBranch.empty() || t=="acceleration_profile" || t=="collision_engine_ready" ||
                t=="operation_timing" || t=="operation_timing_snapshot"))progress(s);
            if(t=="acceleration_profile") {
                execution["gpu_profiles"].push_back(e);
                calls+=e.value("gpu_calls",std::size_t(0));
                for(const auto* k:{"gpu_calls","gpu_seeds"})execution[k]=execution[k].get<std::size_t>()+e.value(k,std::size_t(0));
                execution["gpu_max_batch"]=std::max(execution["gpu_max_batch"].get<std::size_t>(),e.value("gpu_max_batch",std::size_t(0)));
                execution["gpu_ik_seconds"]=execution["gpu_ik_seconds"].get<double>()+e.value("upload_workspace_pack_s",0.)+e.value("launch_sync_s",0.)+e.value("download_s",0.);
            } else if(t=="collision_engine_ready")execution["openmp_workers"]=std::max(execution["openmp_workers"].get<int>(),e.value("workers",0));
            else if(t=="operation_timing" && e.value("operation",std::string())=="collision_clearance_batch")execution["openmp_collision_seconds"]=execution["openmp_collision_seconds"].get<double>()+e.value("seconds",0.);
            else if(t=="coverage_batch_execution") {
                execution["coverage_batches"].push_back(e);
                if(e.contains("collision_seconds"))execution["openmp_collision_seconds"]=execution["openmp_collision_seconds"].get<double>()+e.value("collision_seconds",0.);
            }
        };
        auto r=J::parse(runExternalPlanningJson(document,base,q.dump(),output,cancelled,events));
        check();if(r.contains("error"))throw std::runtime_error(r.at("error").get<std::string>());
        if(r.value("timed_out",false) || r.value("cancelled",false))throw std::runtime_error("Native evaluation interrupted");
        for(const auto& diagnostic:r.value("diagnostics",J::array())) {
            if(diagnostic.value("code",std::string())=="invalid_scene")
                throw std::runtime_error(diagnostic.value("message",std::string("Invalid planning scene")));
        }
        if(requireGpu && !calls)throw std::runtime_error("Native optimization executed no CUDA kernel: "+r.value("diagnostics",J::array()).dump());
        if(!r.contains("candidate_layers") || r.at("candidate_layers").size()!=q.at("points").size())throw std::runtime_error("Incomplete native candidate batch");
        return r;
    }
    bool accepted(const J& c) const {
        return c.value("valid",false) && c.value("ik_valid",false) && c.at("q_rad").size()==6 &&
            fanucBranchEligible(c.at("q_rad").get<std::vector<double>>(),lockedBranch) &&
            c.value("position_error_m",1.)<=request.value("maximum_tcp_position_deviation_m",.001) &&
            c.value("orientation_error_rad",1.)<=request.value("maximum_tcp_orientation_deviation_rad",.01);
    }
    void save() {
        archive["candidate_format"]="rws.free.oringe";archive["candidate_format_version"]=1;
        archive["safe_pose_limit"]=detail::maximumSafeOptimizationPoses;
        archive["revision"]=archive.value("revision",std::size_t(0))+1;
        archive["execution_timing_verified"]=false;archive["controller_cnt_verified"]=false;
        archive["workflow_execution"]=execution;
        detail::validateOptimizationArchive(archive);
        atomicJson(output/"free.oringe.txt",archive,cancelled);
        if(progress)progress(J{{"type","trajectory_candidate_snapshot"},{"path",(output/"free.oringe.txt").generic_u8string()},
            {"revision",archive["revision"]},{"qualified",archive.value("qualified",false)}}.dump());
    }
    void addPose(std::size_t i,J point,const J& configs,const char* source,int round) {
        auto& poses=archive["candidate_layers"][i]["poses"];
        const double minimum=request.value("minimum_clearance_enabled",false)?request.value("minimum_clearance_m",0.):0.;
        for(const auto& c:configs)if(accepted(c))detail::retainSafePose(poses,point,c,minimum,round,source,detail::usesDirectPoseScoring(request));
    }
    Nodes nodes() const {
        Nodes all;
        for(const auto& l:archive.at("candidate_layers")) {
            all.emplace_back();std::size_t pi=0;
            for(const auto& p:l.at("poses")) {for(const auto& c:p.at("configurations"))if(accepted(c))all.back().push_back({pi,c});++pi;}
        }
        return all;
    }
    std::vector<std::size_t> path(const Nodes& all,const J& points,bool controls=false) {
        CartesianMultiIkResult ik;ik.success=true;ik.source.jointNames=request.at("joint_names").get<std::vector<std::string>>();
        const std::size_t offset=currentJoints.empty()?0:1;
        if(offset) {
            // Add the current joints to the graph cost. This is a reference,
            // not a commanded approach move or an exported waypoint.
            robottrajectory::TimedCartesianPoint reference;
            reference.time=points.front().at("time_s").get<double>()-1.;
            ik.source.cartesianControlPoints.points.push_back(reference);
            CartesianIkLayer layer;layer.pointIndex=0;layer.time=reference.time;
            CartesianIkCandidate candidate;candidate.joints=currentJoints;candidate.turns.assign(6,0);
            layer.candidates.push_back(std::move(candidate));ik.layers.push_back(std::move(layer));
        }
        for(std::size_t i=0;i<all.size();++i) {
            if(all[i].empty())return {};
            robottrajectory::TimedCartesianPoint p;p.time=points[i].at("time_s").get<double>();ik.source.cartesianControlPoints.points.push_back(p);
            CartesianIkLayer l;l.pointIndex=i+offset;l.time=p.time;
            for(const auto& node:all[i]){CartesianIkCandidate c;c.joints=node.c.at("q_rad").get<std::vector<double>>();c.turns.assign(6,0);l.candidates.push_back(c);}
            ik.layers.push_back(l);
        }
        LayeredIkGraphOptions opt;opt.maxPaths=1;opt.cancelled=cancelled;
        opt.edgeAdmissible=[&](std::size_t i,const auto& a,const auto& b){
            if(i<offset)return true;
            return detail::optimizationEdge(a.joints,b.joints) && (!controls || !blockedEdges.count(edgeKey(i-offset,a.joints,b.joints)));
        };
        const auto result=ProjectLayeredIkGraph::filter(ik,opt);
        if(!result.success)return {};
        const auto& selections=result.paths.front().selections;
        return {selections.begin()+offset,selections.end()};
    }
    std::vector<std::size_t> problems(const Nodes& all) {
        std::vector<std::size_t> bad;J edges=J::array();
        for(std::size_t i=0;i<all.size();++i) {
            if(all[i].empty())bad.push_back(i);
            if(!i)continue;
            bool connected=false;
            for(const auto& a:all[i-1])for(const auto& b:all[i])if(detail::optimizationEdge(a.c.at("q_rad").get<std::vector<double>>(),b.c.at("q_rad").get<std::vector<double>>()))connected=true;
            if(!connected){bad.push_back(i-1);bad.push_back(i);edges.push_back({i-1,i});}
        }
        // A global graph cut can involve individually reachable adjacent pairs.
        if(bad.empty() && path(all,request["points"]).empty())for(std::size_t i=0;i<all.size();++i)bad.push_back(i);
        std::sort(bad.begin(),bad.end());bad.erase(std::unique(bad.begin(),bad.end()),bad.end());
        archive["problem_points"]=bad;archive["problem_edges"]=edges;return bad;
    }
    void revalidatePool() {
        J q=request;q["points"]=J::array();q["sparse_collision_only"]=false;
        std::vector<std::pair<std::size_t,std::size_t>> addresses;
        for(std::size_t i=0;i<archive["candidate_layers"].size();++i)for(std::size_t k=0;k<archive["candidate_layers"][i]["poses"].size();++k) {
            auto p=archive["candidate_layers"][i]["poses"][k]["point"];p["time_s"]=double(addresses.size());q["points"].push_back(p);addresses.emplace_back(i,k);
        }
        const auto r=evaluate(q);
        for(std::size_t n=0;n<addresses.size();++n) {
            auto [i,k]=addresses[n];auto& p=archive["candidate_layers"][i]["poses"][k];p["configurations"]=J::array();
            for(const auto& c:r["candidate_layers"][n]["candidates"])if(accepted(c))p["configurations"].push_back(c);
            p["state"]=p["configurations"].empty()?"unqualified":"safe";
            p["rejection_counts"]=r["candidate_layers"][n].value("rejection_counts",J::object());
        }
        for(std::size_t i=0;i<archive["candidate_layers"].size();++i) {
            auto old=archive["candidate_layers"][i]["poses"];
            archive["candidate_layers"][i]["poses"]=J::array({old[0]});
            for(std::size_t k=1;k<old.size();++k)addPose(i,old[k]["point"],old[k]["configurations"],"revalidated_pool",old[k].value("search_round",0));
        }
    }
    void search(const std::vector<std::size_t>& bad,int round) {
        if(bad.empty())return;
        J q=request;q["points"]=J::array();q["sparse_collision_only"]=true;q["single_point_coverage"]=true;
        q["retained_safe_pose_count"]=detail::maximumSafeOptimizationPoses;q["retain_clearance_fallback"]=false;
        q["point_search_max_angle_deg"]=round==1?30.:60.;
        q["point_search_roll_step_deg"]=request.value("point_search_roll_step_deg",3.);
        q["point_search_min_distances_m"]=J::array();q["point_search_max_distances_m"]=J::array();
        std::vector<std::size_t> sprayIndices,ordinary;
        for(auto i:bad) {
            const auto& p=archive["candidate_layers"][i]["poses"][0]["point"];
            if(!p.contains("spray") || !p["spray"].value("fixed_target",false) || p.value("point_type",0)==2){ordinary.push_back(i);continue;}
            auto source=p;source["time_s"]=double(sprayIndices.size());q["points"].push_back(source);sprayIndices.push_back(i);
            const double d=p["spray"].at("distance_mm").get<double>()*.001;
            q["point_search_min_distances_m"].push_back(d);q["point_search_max_distances_m"].push_back(d);
        }
        if(!sprayIndices.empty()) {
            const auto r=evaluate(q);
            for(std::size_t n=0;n<sprayIndices.size();++n)for(const auto& c:r["candidate_layers"][n]["candidates"]) {
                if(!accepted(c) || !c.contains("native_fk_tcp_pose"))continue;
                auto p=archive["candidate_layers"][sprayIndices[n]]["poses"][0]["point"];
                p["position_m"]=c["native_fk_tcp_pose"]["position_m"];p["quaternion_xyzw"]=c["native_fk_tcp_pose"]["quaternion_xyzw"];
                addPose(sprayIndices[n],p,J::array({c}),"spherical",round);
            }
        }
        // Pose-only inputs have no authorized spray target. Rotate about their
        // own TCP, keeping its position fixed; never invent a target or spray distance.
        if(!ordinary.empty()) {
            J b=request;b["points"]=J::array();b["sparse_collision_only"]=false;b["ik_seed_count"]=1;
            std::vector<std::size_t> owner;
            for(auto i:ordinary) {
                const auto& ref=archive["candidate_layers"][i]["poses"][0]["point"];
                const auto qr=quat(ref);const Eigen::Vector3d z=qr*Eigen::Vector3d::UnitZ(),x=qr*Eigen::Vector3d::UnitX(),y=z.cross(x).normalized();
                detail::forEachSinglePointSeed(z,x,y,round==1?30.:60.,request.value("point_search_step_angle_deg",3.),0,0,0,3,
                    request.value("point_search_roll_step_deg",3.),65.,[&](const auto& s){
                        check();J p=ref;p.erase("spray");rotation(p,Eigen::Quaterniond::FromTwoVectors(z,s.direction)*qr*Eigen::Quaterniond(Eigen::AngleAxisd(s.roll,Eigen::Vector3d::UnitZ())));
                        p["time_s"]=double(owner.size());b["points"].push_back(std::move(p));owner.push_back(i);
                    });
            }
            const auto r=evaluate(b);
            for(std::size_t n=0;n<owner.size();++n)addPose(owner[n],b["points"][n],r["candidate_layers"][n]["candidates"],"spherical",round);
        }
        revalidatePool();save();
    }
    Eigen::Isometry3d fk(const std::vector<double>& q) {
        std::string error;if(!scene->setState(q,&error))throw std::runtime_error(error);
        return input.inverse()*scene->linkWorldTransform(link)*tcp;
    }
    bool singularSafe(const std::vector<double>& q) {
        const auto t=fk(q);Eigen::Matrix<double,6,6> jac;
        for(int j=0;j<6;++j){auto v=q;const double h=q[j]+1e-5>bounds[j].upper?-1e-5:1e-5;v[j]+=h;const auto p=fk(v);
            jac.block<3,1>(0,j)=(p.translation()-t.translation())/(h*request.value("jacobian_length_scale_m",1.));
            const Eigen::AngleAxisd aa(p.linear()*t.linear().transpose());jac.block<3,1>(3,j)=aa.axis()*aa.angle()/h;}
        return jac.allFinite() && Eigen::JacobiSVD<Eigen::Matrix<double,6,6>>(jac).singularValues().minCoeff()>=request.value("minimum_singular_value",1e-4);
    }
    bool verify(const J& points,const J& joints) {
        check();failedSample=0;if(points.size()!=joints.size() || joints.empty())return false;
        std::vector<detail::BatchStateTask> tasks;std::vector<std::size_t> taskSamples;
        for(std::size_t i=0;i<joints.size();++i) {
            failedSample=i;const auto q=joints[i].at("q_rad").get<std::vector<double>>();
            if(q.size()!=6 || !fanucBranchEligible(q,lockedBranch) || !singularSafe(q))return false;
            const auto actual=fk(q);
            if((actual.translation()-vec(points[i].at("position_m"))).norm()>request.value("maximum_tcp_position_deviation_m",.001) ||
                Eigen::Quaterniond(actual.linear()).angularDistance(quat(points[i]))>request.value("maximum_tcp_orientation_deviation_rad",.01))return false;
            tasks.push_back({q,false,{}});taskSamples.push_back(i);
            if(!i)continue;
            const auto a=joints[i-1].at("q_rad").get<std::vector<double>>();if(!detail::optimizationEdge(a,q))return false;
            double delta=0;for(int j=0;j<6;++j)delta=std::max(delta,std::abs(q[j]-a[j]));
            const auto steps=std::max<std::size_t>(1,std::ceil(delta/.01));
            for(std::size_t k=1;k<steps;++k) {
                check();const double f=double(k)/steps;auto v=q;for(int j=0;j<6;++j)v[j]=a[j]+f*(q[j]-a[j]);
                const auto target=interpolate(points[i-1],points[i],f);const auto p=fk(v);
                if((p.translation()-vec(target["position_m"])).norm()>request.value("maximum_tcp_position_deviation_m",.001) ||
                    Eigen::Quaterniond(p.linear()).angularDistance(quat(target))>request.value("maximum_tcp_orientation_deviation_rad",.01) || !fanucBranchEligible(v,lockedBranch) || !singularSafe(v))return false;
                tasks.push_back({std::move(v),false,{}});taskSamples.push_back(i);
            }
        }
        const auto start=Clock::now();const auto measured=collision->states(tasks,request.value("minimum_clearance_enabled",false)?request.value("minimum_clearance_m",0.):0.,cancelled,true);
        execution["openmp_collision_seconds"]=execution["openmp_collision_seconds"].get<double>()+std::chrono::duration<double>(Clock::now()-start).count();
        execution["openmp_workers"]=std::max(execution["openmp_workers"].get<int>(),int(collision->workerCount()));
        archive["final_replay_states"]=tasks.size();
        if(measured.size()!=tasks.size())return false;
        for(std::size_t k=0;k<measured.size();++k)if(!measured[k].measured || !measured[k].validation.valid) {
            failedSample=taskSamples[k];return false;
        }
        return true;
    }
    double jointCost(const std::vector<std::vector<double>>& qs,const J& points) const {
        double cost=0;std::vector<double> previous(6,0.);double previousDt=0;
        for(std::size_t i=1;i<qs.size();++i) {
            const double dt=points[i]["time_s"].get<double>()-points[i-1]["time_s"].get<double>();if(!(dt>0))throw std::runtime_error("Nonpositive trajectory interval");
            for(int j=0;j<6;++j) {
                const double v=(qs[i][j]-qs[i-1][j])/dt;
                cost+=std::pow(v/bounds[j].maxVelocity,2);
                const double a=(v-previous[j])/(i>1?.5*(dt+previousDt):.5*dt);
                cost+=.49*std::pow(a/bounds[j].maxAcceleration,2);previous[j]=v;
            }
            previousDt=dt;
        }
        if(previousDt>0)for(int j=0;j<6;++j)cost+=.49*std::pow(2*previous[j]/previousDt/bounds[j].maxAcceleration,2);
        return cost;
    }
    double localJointCost(const std::vector<std::vector<double>>& qs,const J& points,std::size_t center) const {
        double value=0;
        const auto velocity=[&](std::size_t k,int j){return (qs[k][j]-qs[k-1][j])/(points[k]["time_s"].get<double>()-points[k-1]["time_s"].get<double>());};
        for(std::size_t k=std::max<std::size_t>(1,center);k<qs.size() && k<=center+1;++k)
            for(int j=0;j<6;++j)value+=std::pow(velocity(k,j)/bounds[j].maxVelocity,2);
        for(std::size_t k=std::max<std::size_t>(1,center);k<qs.size() && k<=center+2;++k) {
            const double h=points[k]["time_s"].get<double>()-points[k-1]["time_s"].get<double>();
            const double hp=k>1?points[k-1]["time_s"].get<double>()-points[k-2]["time_s"].get<double>():0;
            for(int j=0;j<6;++j)value+=.49*std::pow((velocity(k,j)-(k>1?velocity(k-1,j):0))/(.5*(h+hp))/bounds[j].maxAcceleration,2);
        }
        if(center+2>=qs.size() && qs.size()>1) {
            const auto n=qs.size()-1;const double dt=points[n]["time_s"].get<double>()-points[n-1]["time_s"].get<double>();
            for(int j=0;j<6;++j)value+=.49*std::pow(2*velocity(n,j)/dt/bounds[j].maxAcceleration,2);
        }
        return value;
    }
    void improveSelections(const Nodes& all,std::vector<std::size_t>& chosen,const J& points) {
        std::vector<std::vector<double>> qs;for(std::size_t i=0;i<chosen.size();++i)qs.push_back(all[i][chosen[i]].c["q_rad"].get<std::vector<double>>());
        double best=jointCost(qs,points);archive["joint_optimization"]={{"solver","native_joint_velocity_acceleration_coordinate_search"},{"initial_cost",best}};
        for(int sweep=0;sweep<4;++sweep) {
            bool changed=false;
            for(std::size_t i=0;i<all.size();++i) {
                check();auto keep=chosen[i];const double old=localJointCost(qs,points,i);double localBest=old;
                for(std::size_t k=0;k<all[i].size();++k) {
                    const auto q=all[i][k].c["q_rad"].get<std::vector<double>>();
                    if((i && !detail::optimizationEdge(qs[i-1],q)) || (i+1<qs.size() && !detail::optimizationEdge(q,qs[i+1])))continue;
                    qs[i]=q;const double cost=localJointCost(qs,points,i);
                    if(cost<localBest-1e-10){localBest=cost;keep=k;changed=true;}
                }
                chosen[i]=keep;qs[i]=all[i][keep].c["q_rad"].get<std::vector<double>>();
                best+=localBest-old;
            }
            if(!changed)break;
        }
        archive["joint_optimization"]["final_cost"]=best;
    }
    bool densePath(const J& selected,const std::vector<J>& anchors,J& dense,J& joints) {
        dense=J::array();joints=J::array();std::vector<std::size_t> controlIndices;
        for(std::size_t i=0;i+1<selected.size();++i) {
            controlIndices.push_back(dense.size());const auto& a=selected[i];const auto& b=selected[i+1];
            const auto n=std::max<std::size_t>({1,std::size_t(std::ceil((vec(b["position_m"])-vec(a["position_m"])).norm()/.001)),std::size_t(std::ceil(quat(a).angularDistance(quat(b))/(detail::optimizationPi/180.)))});
            for(std::size_t k=0;k<n;++k)dense.push_back(k?interpolate(a,b,double(k)/n):a);
        }
        controlIndices.push_back(dense.size());dense.push_back(selected.back());
        auto q=request;q["points"]=dense;auto r=evaluate(q);Nodes options(dense.size());
        for(std::size_t i=0;i<dense.size();++i)for(const auto& c:r["candidate_layers"][i]["candidates"])if(accepted(c))options[i].push_back({0,c});
        for(std::size_t i=0;i<controlIndices.size();++i){options[controlIndices[i]].clear();options[controlIndices[i]].push_back({0,anchors[i]});}
        auto selectedPath=path(options,dense);
        const auto locate=[&](std::size_t sample){const auto it=std::lower_bound(controlIndices.begin(),controlIndices.end(),sample);failedEdge=std::min(controlIndices.size()>1?controlIndices.size()-2:0,it==controlIndices.begin()?0:std::size_t(it-controlIndices.begin()-1));};
        if(selectedPath.empty()) {
            std::vector<bool> reachable(options.front().size(),true);
            for(std::size_t i=1;i<options.size();++i) {
                std::vector<bool> next(options[i].size(),false);
                for(std::size_t b=0;b<options[i].size();++b)for(std::size_t a=0;a<reachable.size();++a)
                    if(reachable[a] && detail::optimizationEdge(options[i-1][a].c["q_rad"].get<std::vector<double>>(),options[i][b].c["q_rad"].get<std::vector<double>>())){next[b]=true;break;}
                if(std::none_of(next.begin(),next.end(),[](bool b){return b;})){locate(i);return false;}reachable=std::move(next);
            }
            locate(0);return false;
        }
        for(std::size_t i=0;i<dense.size();++i)joints.push_back({{"time_s",dense[i]["time_s"]},{"q_rad",options[i][selectedPath[i]].c["q_rad"]}});
        archive["control_sample_indices"]=controlIndices;
        const bool safe=verify(dense,joints);if(!safe)locate(failedSample);return safe;
    }
    J turnedPoint(std::size_t i,const J& current,const Eigen::Vector3d& delta) const {
        J p=current;const double angle=delta.norm();if(angle>0)rotation(p,quat(current)*Eigen::Quaterniond(Eigen::AngleAxisd(angle,delta/angle)));
        const auto& original=archive.at("candidate_layers")[i]["poses"][0]["point"];
        const Eigen::Quaterniond rel=quat(original).conjugate()*quat(p);
        // Reuse the first two single-point spherical windows: tilt <=60deg,
        // roll <=65deg about the immutable original TCP axis.
        const double tilt=std::acos(std::clamp((rel*Eigen::Vector3d::UnitZ()).z(),-1.,1.));
        const double roll=2*std::atan2(rel.z(),rel.w());
        if(tilt>60*detail::optimizationPi/180.+1e-9 || std::abs(std::remainder(roll,2*detail::optimizationPi))>65*detail::optimizationPi/180.+1e-9)return J();
        if(p.contains("spray") && p["spray"].value("fixed_target",false) && p.value("point_type",0)!=2) {
            const auto& s=p["spray"];const double d=s.at("distance_mm").get<double>()*.001;
            p["position_m"]=xyz(vec(s.at("target_mm"))*.001-d*(quat(p)*vec(s.at("axis_tool"))));
        }
        p.erase("robot_solution");return p;
    }
    void refinePoses(J& selected,std::vector<J>& controls,J& dense,J& joints) {
        if(selected.size()<3)return;
        const auto n=selected.size();const int cols=int(3*(n-2)),vrows=int(6*(n-1)),rows=vrows+int(6*n);
        std::vector<double> h(n-1);for(std::size_t i=1;i<n;++i)h[i-1]=selected[i]["time_s"].get<double>()-selected[i-1]["time_s"].get<double>();
        const auto residual=[&](const std::vector<std::vector<double>>& qs){
            Eigen::VectorXd r=Eigen::VectorXd::Zero(rows);
            for(std::size_t i=1;i<n;++i)for(int j=0;j<6;++j)r[int(6*(i-1))+j]=(qs[i][j]-qs[i-1][j])/h[i-1]/bounds[j].maxVelocity;
            for(std::size_t i=0;i<n;++i)for(int j=0;j<6;++j){
                const double left=i?(qs[i][j]-qs[i-1][j])/h[i-1]:0,right=i+1<n?(qs[i+1][j]-qs[i][j])/h[i]:0;
                const double dt=.5*((i?h[i-1]:0)+(i+1<n?h[i]:0));r[vrows+int(6*i)+j]=.7*(right-left)/dt/bounds[j].maxAcceleration;
            }
            return r;
        };
        archive["joint_optimization"]["pose_solver"]="native_sparse_damped_gauss_newton";
        archive["joint_optimization"]["pose_trials"]=J::array();
        for(int iteration=0;iteration<4;++iteration) {
            check();std::vector<std::vector<double>> qs;for(const auto& c:controls)qs.push_back(c["q_rad"].get<std::vector<double>>());
            const auto r=residual(qs);const double initial=r.squaredNorm();
            auto batch=request;batch["points"]=J::array();std::vector<std::pair<std::size_t,int>> addresses;const double epsilon=.001;
            for(std::size_t i=1;i+1<n;++i)for(int axis=0;axis<3;++axis){Eigen::Vector3d delta=Eigen::Vector3d::Zero();delta[axis]=epsilon;auto p=turnedPoint(i,selected[i],delta);if(p.is_null())continue;p["time_s"]=double(addresses.size());batch["points"].push_back(p);addresses.emplace_back(i,axis);}
            if(addresses.empty())break;
            const auto feedback=evaluate(batch);std::vector<Eigen::Triplet<double>> entries;
            for(std::size_t k=0;k<addresses.size();++k) {
                const auto [i,axis]=addresses[k];J best;double distance=std::numeric_limits<double>::infinity();
                for(const auto& c:feedback["candidate_layers"][k]["candidates"])if(accepted(c)) {
                    const auto q=c["q_rad"].get<std::vector<double>>();double d=0;for(int j=0;j<6;++j)d+=std::pow(q[j]-qs[i][j],2);
                    if(d<distance){distance=d;best=c;}
                }
                if(best.is_null() || distance>.1)continue;
                const auto q=best["q_rad"].get<std::vector<double>>();const int col=int(3*(i-1))+axis;
                for(int j=0;j<6;++j) {
                    const double derivative=(q[j]-qs[i][j])/epsilon;
                    entries.emplace_back(int(6*(i-1))+j,col,derivative/h[i-1]/bounds[j].maxVelocity);
                    entries.emplace_back(int(6*i)+j,col,-derivative/h[i]/bounds[j].maxVelocity);
                    for(std::size_t knot=i-1;knot<=i+1;++knot) {
                        const double dt=.5*((knot?h[knot-1]:0)+(knot+1<n?h[knot]:0));double coefficient=0;
                        if(knot==i-1)coefficient=1/h[i-1];
                        else if(knot==i)coefficient=-1/h[i-1]-1/h[i];
                        else coefficient=1/h[i];
                        entries.emplace_back(vrows+int(6*knot)+j,col,.7*coefficient*derivative/dt/bounds[j].maxAcceleration);
                    }
                }
            }
            Eigen::SparseMatrix<double> jac(rows,cols);jac.setFromTriplets(entries.begin(),entries.end());
            Eigen::SparseMatrix<double> normal=jac.transpose()*jac;
            for(int c=0;c<cols;++c)normal.coeffRef(c,c)+=.01;
            Eigen::SimplicialLDLT<Eigen::SparseMatrix<double>> solver;solver.compute(normal);if(solver.info()!=Eigen::Success)break;
            Eigen::VectorXd step=solver.solve(-jac.transpose()*r);if(solver.info()!=Eigen::Success || !step.allFinite())break;
            double largest=0;for(std::size_t i=1;i+1<n;++i)largest=std::max(largest,step.segment<3>(int(3*(i-1))).norm());
            if(largest<1e-5)break;if(largest>3*detail::optimizationPi/180.)step*=3*detail::optimizationPi/180./largest;
            bool improved=false;
            for(double scale:{1.,.5}) {
                J trial=selected;batch=request;batch["points"]=J::array();bool allowed=true;
                for(std::size_t i=0;i<n;++i){auto p=(i && i+1<n)?turnedPoint(i,selected[i],scale*step.segment<3>(int(3*(i-1)))):selected[i];if(p.is_null()){allowed=false;break;}trial[i]=p;p["time_s"]=double(i);batch["points"].push_back(p);}
                if(!allowed)continue;
                auto result=evaluate(batch);std::vector<J> next;auto nextQ=qs;
                for(std::size_t i=0;i<n;++i) {
                    J best;double distance=std::numeric_limits<double>::infinity();
                    for(const auto& c:result["candidate_layers"][i]["candidates"])if(accepted(c)){const auto q=c["q_rad"].get<std::vector<double>>();double d=0;for(int j=0;j<6;++j)d+=std::pow(q[j]-qs[i][j],2);if(d<distance){distance=d;best=c;}}
                    if(best.is_null()){allowed=false;break;}next.push_back(best);nextQ[i]=best["q_rad"].get<std::vector<double>>();
                }
                if(!allowed)continue;const double cost=residual(nextQ).squaredNorm();if(cost>=initial-1e-9)continue;
                const auto savedIndices=archive["control_sample_indices"];J trialDense,trialJoints;const bool safe=densePath(trial,next,trialDense,trialJoints);if(!safe)archive["control_sample_indices"]=savedIndices;
                archive["joint_optimization"]["pose_trials"].push_back({{"iteration",iteration},{"scale",scale},{"before_cost",initial},{"after_cost",cost},{"full_path_safe",safe}});
                if(!safe)continue;
                const auto savedLayers=archive["candidate_layers"];
                for(std::size_t i=1;i+1<n;++i)addPose(i,trial[i],J::array({next[i]}),"joint_optimization",0);
                bool retained=true;for(std::size_t i=1;i+1<n;++i){bool found=false;for(const auto& p:archive["candidate_layers"][i]["poses"])if(samePose(p["point"],trial[i]))found=true;retained=retained&&found;}
                if(!retained){archive["candidate_layers"]=savedLayers;archive["control_sample_indices"]=savedIndices;continue;}
                selected=trial;controls=next;dense=std::move(trialDense);joints=std::move(trialJoints);improved=true;break;
            }
            if(!improved)break;
        }
    }
};
}

std::string runTrajectoryOptimization(const simulation_project::ProjectDocument& document,
    const std::filesystem::path& base,const std::string& serialized,const std::filesystem::path& output,
    std::function<bool()> cancelled,std::function<void(const std::string&)> progress) {
    auto request=J::parse(serialized);
    const bool fromCurrent=request.value("configuration_only_from_current",false);
    std::optional<simulation_project::ProjectDocument> collisionSnapshot;
    if(fromCurrent && !document.collision.query.enabled) {
        collisionSnapshot=document;
        collisionSnapshot->collision.query.enabled=true;
    }
    const auto& planningDocument=collisionSnapshot?*collisionSnapshot:document;
    Optimizer o{planningDocument,base,output,std::move(request),J::object(),{},cancelled,progress};
    // Aggregate initialization above deliberately does not reuse any imported safety cache.
    o.execution={{"gpu_calls",0},{"gpu_seeds",0},{"gpu_max_batch",0},{"openmp_workers",0},{"gpu_ik_seconds",0.},{"openmp_collision_seconds",0.}};
    try {
        std::filesystem::create_directories(output);o.request.erase("one_click_optimization");
        if(o.request.contains("pose_search") || o.request.contains("workpiece"))throw std::runtime_error("One-click optimization uses the loaded scene at its current placement");
        if(o.request.at("joint_names").size()!=6 || o.request.at("points").empty())throw std::runtime_error("Optimization requires six axes and a loaded Cartesian trajectory");
        o.request["sparse_collision_only"]=false;o.request["single_point_coverage"]=false;
        o.request["ignore_joint_limits"]=false;
        o.request["ik_seed_count"]=o.request.value("ik_seed_count",32);o.request["ik_max_candidates_per_point"]=4096;
        o.request["continuity_policy"]="geometric_no_flip";o.request["turn_planning_complete_input"]=false;
        double last=-1;
        for(auto& p:o.request["points"]) {
            const double t=p.at("time_s").get<double>();if(!std::isfinite(t) || t<=last)throw std::runtime_error("Source times must be finite and strictly increasing");last=t;
            p["cnt"]=detail::optimizationCnt(p);p["motion"]="L";p["effective_motion"]="L";
        }
        o.archive=o.request;o.archive["qualified"]=false;o.archive["status"]="candidate_unverified";
        if(fromCurrent) {
            const auto robotId=o.request.at("robot_id").get<std::string>();
            const auto names=o.request.at("joint_names").get<std::vector<std::string>>();
            if(!verifiedFanucBranchModel(planningDocument,base,robotId,names))
                throw std::runtime_error("Current-configuration optimization requires a verified FANUC controller model");
            const auto robot=std::find_if(planningDocument.robots.begin(),planningDocument.robots.end(),[&](const auto& r){return r.id==robotId;});
            for(const auto& name:names) {
                const auto joint=std::find_if(robot->initialJoints.begin(),robot->initialJoints.end(),[&](const auto& j){return j.jointName==name;});
                if(joint==robot->initialJoints.end())throw std::runtime_error("Missing current joint: "+name);
                o.currentJoints.push_back(joint->value);
            }
            const auto config=m710ControllerConfiguration(o.currentJoints);
            o.lockedBranch=config.substr(0,5);
            o.request["use_snapshot_seed"]=false;
            o.request["seed_joints_rad"]=o.currentJoints;
            o.archive["initial_fanuc_configuration"]=config;
            o.archive["required_fanuc_configuration"]=o.lockedBranch;
            o.archive["initial_q_rad"]=o.currentJoints;
            o.archive["collision_enabled_in_snapshot"]=bool(collisionSnapshot);
            o.archive["spherical_search_rounds"]=0;
            o.archive["current_to_first_point_motion_verified"]=false;
        }
        o.archive["candidate_layers"]=J::array();
        for(std::size_t i=0;i<o.request["points"].size();++i) {
            const auto& point=o.request["points"][i];
            auto entry=detail::originalPoseEntry(point);
            if(fromCurrent)entry["point"]=point;
            o.archive["candidate_layers"].push_back({{"point_index",i},{"poses",J::array({std::move(entry)})}});
        }
        o.stage("batch_diagnosis");o.revalidatePool();const auto initial=o.nodes();auto bad=o.problems(initial);o.archive["initial_problem_points"]=bad;
        J suppliedProblems=J::array(),suppliedEdges=J::array();
        for(std::size_t i=0;i<o.request["points"].size();++i) {
            const auto& point=o.request["points"][i];
            const auto sol=point.value("robot_solution",J::object());
            if(sol.contains("q_rad")) {
                const auto q=sol["q_rad"].get<std::vector<double>>();bool matched=false;
                for(const auto& node:initial[i])if(samePose(o.archive["candidate_layers"][i]["poses"][node.pose]["point"],point)) {
                    const auto root=node.c["q_rad"].get<std::vector<double>>();
                    if(q.size()==root.size() && std::equal(q.begin(),q.end(),root.begin(),[](double a,double b){return std::isfinite(a) && std::abs(a-b)<1e-4;}))matched=true;
                }
                if(!matched)suppliedProblems.push_back({{"point_index",i},{"reason","supplied_configuration_not_in_safe_gpu_roots"}});
                if(i && o.request["points"][i-1].contains("robot_solution") && o.request["points"][i-1]["robot_solution"].contains("q_rad") &&
                    !detail::optimizationEdge(o.request["points"][i-1]["robot_solution"]["q_rad"].get<std::vector<double>>(),q))suppliedEdges.push_back({i-1,i});
            }
        }
        o.archive["supplied_configuration_problems"]=suppliedProblems;o.archive["supplied_discontinuous_edges"]=suppliedEdges;
        if(!fromCurrent && o.request.contains("candidate_layers")) {
            J imported=o.request;imported["candidate_format"]="rws.free.oringe";imported["candidate_format_version"]=1;detail::validateOptimizationArchive(imported);
            // Preserve geometry only, including the true original reference. All
            // configurations are regenerated and checked against this snapshot.
            o.archive["candidate_layers"]=imported["candidate_layers"];
            for(auto& l:o.archive["candidate_layers"])for(auto& p:l["poses"])p["configurations"]=J::array();
            o.revalidatePool();
        }
        if(!fromCurrent)o.save();
        o.stage("same_tcp_configurations");auto all=o.nodes();
        const auto choosePath=[&]() {
            auto originals=all;
            for(auto& layer:originals)layer.erase(std::remove_if(layer.begin(),layer.end(),[](const Node& node){return node.pose!=0;}),layer.end());
            // Original-pose roots are the first nodes of each layer, so their
            // indices remain valid in the complete pool. Exhaust these before
            // allowing a replacement pose, including after an interior failure.
            auto result=o.path(originals,o.request["points"],true);
            return result.empty()?o.path(all,o.request["points"],true):result;
        };
        auto chosen=choosePath();
        if(fromCurrent && chosen.empty()) {
            const auto missing=std::find_if(all.begin(),all.end(),[](const auto& layer){return layer.empty();});
            const auto reason=missing==all.end()?std::string("no continuous control-point path"):
                "no qualified inverse solution at point "+std::to_string(std::distance(all.begin(),missing)+1);
            throw std::runtime_error(o.lockedBranch+": "+reason);
        }
        ProjectPlanningRequest sr;sr.robotId=o.request["robot_id"].get<std::string>();sr.jointNames=o.request["joint_names"].get<std::vector<std::string>>();sr.collisionDetectorIds=o.request["detector_ids"].get<std::vector<std::string>>();
        sr.minimumClearanceEnabled=o.request.value("minimum_clearance_enabled",false);sr.minimumClearance=sr.minimumClearanceEnabled?o.request.value("minimum_clearance_m",0.):0.;
        std::string error;o.scene=ProjectPlanningSceneBuilder::build(planningDocument,base,sr,&error);if(!o.scene)throw std::runtime_error(error);
        o.bounds=o.scene->jointBounds();
        const auto limits=[&](const char* key,bool acceleration){
            if(o.request.contains(key)) {
                const auto v=o.request[key].get<std::vector<double>>();if(v.size()!=6)throw std::runtime_error("Expected six joint limits");
                for(int j=0;j<6;++j){double& dest=acceleration?o.bounds[j].maxAcceleration:o.bounds[j].maxVelocity;if(!std::isfinite(v[j]) || v[j]<=0)throw std::runtime_error("Invalid joint limit");dest=dest>0?std::min(dest,v[j]):v[j];}
            }
        };
        limits("max_joint_velocities_rad_s",false);limits("max_joint_accelerations_rad_s2",true);
        if(o.bounds.size()!=6)throw std::runtime_error("Expected six robot joint bounds");
        J accelerationSources=J::array();
        const double planningAcceleration=o.request.value("planning_acceleration_target_rad_s2",1.);
        if(!std::isfinite(planningAcceleration) || planningAcceleration<=0)throw std::runtime_error("Invalid planning acceleration target");
        for(auto& b:o.bounds) {
            if(!std::isfinite(b.maxVelocity) || b.maxVelocity<=0)throw std::runtime_error("Robot velocity limits missing; supply explicit verified limits");
            const bool known=std::isfinite(b.maxAcceleration) && b.maxAcceleration>0;
            accelerationSources.push_back(known?"model_or_explicit_limit":"planning_target_not_controller_limit");
            if(!known)b.maxAcceleration=planningAcceleration;
        }
        o.archive["acceleration_limit_sources"]=accelerationSources;
        o.archive["planning_acceleration_target_rad_s2"]=planningAcceleration;
        o.collision=std::make_unique<detail::CdfQueryBatch>(*o.scene,planningDocument,base,sr,detail::collisionWorkerCount(),false,cancelled);
        if(o.collision->workerCount()<2)throw std::runtime_error("Parallel OpenMP collision backend unavailable");
        J selected=J::array();
        const auto materialize=[&](){J p=J::array();for(std::size_t i=0;i<chosen.size();++i){auto v=o.archive["candidate_layers"][i]["poses"][all[i][chosen[i]].pose]["point"];v["time_s"]=o.request["points"][i]["time_s"];p.push_back(v);}return p;};
        if(!chosen.empty())selected=materialize();
        // Resolve the saved tool and input frame through the authoritative parser.
        auto toolReport=o.evaluate(o.request);o.link=toolReport.at("tcp").at("link").get<std::string>();const auto& t=toolReport.at("tcp");o.tcp.translation()=vec(t.at("position_m"));o.tcp.linear()=quat(t).toRotationMatrix();
        const auto frame=o.request.value("frame",std::string("user"));
        if(frame=="user")for(const auto& e:document.extensions)if(e.key=="rws.user_frame") {const auto v=J::parse(e.serializedPayload);o.input.translation()=Eigen::Vector3d(v.at("x").get<double>(),v.at("y").get<double>(),v.at("z").get<double>());o.input.linear()=(Eigen::AngleAxisd(v.at("yaw").get<double>(),Eigen::Vector3d::UnitZ())*Eigen::AngleAxisd(v.at("pitch").get<double>(),Eigen::Vector3d::UnitY())*Eigen::AngleAxisd(v.at("roll").get<double>(),Eigen::Vector3d::UnitX())).toRotationMatrix();}
        if(frame=="workpiece") {const auto id=o.request.at("workpiece_id").get<std::string>();const auto it=std::find_if(document.objects.begin(),document.objects.end(),[&](const auto& v){return v.id==id;});if(it==document.objects.end())throw std::runtime_error("Missing workpiece frame");const auto& v=it->transform;o.input.translation()=Eigen::Vector3d(v.x,v.y,v.z);o.input.linear()=(Eigen::AngleAxisd(v.yaw,Eigen::Vector3d::UnitZ())*Eigen::AngleAxisd(v.pitch,Eigen::Vector3d::UnitY())*Eigen::AngleAxisd(v.roll,Eigen::Vector3d::UnitX())).toRotationMatrix();}
        J dense,joints;std::vector<J> controls;
        const auto takeControls=[&](){std::vector<J> c;for(std::size_t i=0;i<chosen.size();++i)c.push_back(all[i][chosen[i]].c);return c;};
        bool safe=false;int searchRound=0;std::size_t pathTrials=0;
        std::set<std::size_t> failedNeighborhood;
        // Replan after a failed interior, retaining exact failed endpoint pairs.
        // No CPU IK fallback and no geometry/GPU batch truncation is used.
        while(!safe) {
            if(!chosen.empty()) {
                selected=materialize();controls=takeControls();o.stage("dense_gpu_path");++pathTrials;
                safe=o.densePath(selected,controls,dense,joints);
                if(safe)break;
                if(chosen.size()<2)throw std::runtime_error("Single-point exact replay failed");
                const auto edge=o.failedEdge;failedNeighborhood.insert(edge);failedNeighborhood.insert(edge+1);
                o.blockedEdges.insert(o.edgeKey(edge,controls[edge]["q_rad"].get<std::vector<double>>(),controls[edge+1]["q_rad"].get<std::vector<double>>()));
                chosen=choosePath();
                // Bound full-path retries explicitly; unresolved paths remain failed.
                if(!chosen.empty() && pathTrials<30)continue;
            }
            if(fromCurrent || searchRound>=2)break;
            auto repair=o.problems(all);repair.insert(repair.end(),failedNeighborhood.begin(),failedNeighborhood.end());
            if(repair.empty())for(std::size_t i=0;i<all.size();++i)repair.push_back(i);
            std::sort(repair.begin(),repair.end());repair.erase(std::unique(repair.begin(),repair.end()),repair.end());
            ++searchRound;o.stage(searchRound==1?"spherical_round_1":"spherical_round_2");o.search(repair,searchRound);
            all=o.nodes();o.blockedEdges.clear();chosen=choosePath();pathTrials=0;
        }
        o.archive["dense_path_search"]={{"last_round",searchRound},{"last_round_path_trials",pathTrials},{"max_path_trials_per_round",30}};
        if(!safe)throw std::runtime_error(fromCurrent?
            o.lockedBranch+": no verified dense path near control edge "+std::to_string(o.failedEdge+1):
            "No verified dense path found within two spherical rounds and configuration path budget");
        if(!fromCurrent) {
        o.stage("joint_velocity_acceleration");
        const auto baselineChosen=chosen;const auto baselineIndices=o.archive["control_sample_indices"];
        o.improveSelections(all,chosen,o.request["points"]);
        auto trialSelected=materialize();auto trialControls=takeControls();J trialDense,trialJoints;
        if(chosen!=baselineChosen && o.densePath(trialSelected,trialControls,trialDense,trialJoints)) {
            selected=std::move(trialSelected);controls=std::move(trialControls);dense=std::move(trialDense);joints=std::move(trialJoints);
            o.archive["joint_optimization"]["configuration_improvement_accepted"]=true;
        } else {chosen=baselineChosen;o.archive["control_sample_indices"]=baselineIndices;o.archive["joint_optimization"]["configuration_improvement_accepted"]=false;}
        o.refinePoses(selected,controls,dense,joints);
        }
        std::vector<std::vector<double>> finalQs;for(const auto& c:controls)finalQs.push_back(c["q_rad"].get<std::vector<double>>());
        o.archive["joint_optimization"]["accepted_final_cost"]=o.jointCost(finalQs,selected);
        o.stage("independent_final_replay");if(!o.verify(dense,joints))throw std::runtime_error("Independent exact-configuration path replay failed");
        const auto anchors=o.archive["control_sample_indices"].get<std::vector<std::size_t>>();
        robottrajectory::JointTrajectory timed;
        for(const auto& c:joints){decltype(timed.points)::value_type p;p.time=c["time_s"].get<double>();p.q=c["q_rad"].get<std::vector<double>>();timed.points.push_back(p);}
        const auto before=evaluateTrajectoryQuality(timed,o.bounds,1.,1.);
        // One-click optimization changes poses/configurations, never commanded speed.
        // Keep the original timing even when sampled joint limits remain exceeded.
        o.archive["speed_policy"]="preserve_source_speed";
        o.archive["retiming_applied"]=false;
        const auto after=evaluateTrajectoryQuality(timed,o.bounds,1.,1.);
        o.archive["joint_timing_limits_satisfied"]=after.timingValid && after.velocityLimitViolations==0 && after.accelerationLimitViolations==0;
        o.archive["joint_velocity_limit_violations"]=after.velocityLimitViolations;
        o.archive["joint_acceleration_limit_violations"]=after.accelerationLimitViolations;
        for(std::size_t i=0;i<joints.size();++i)joints[i]["time_s"]=timed.points[i].time;
        o.archive["joint_optimization"]["timing"]={{"duration_before_s",before.duration},{"duration_after_s",after.duration},{"peak_velocity_before",before.jointPeakVelocities},{"peak_velocity_after",after.jointPeakVelocities},{"peak_acceleration_before",before.jointPeakAccelerations},{"peak_acceleration_after",after.jointPeakAccelerations},{"velocity_limits",after.jointVelocityLimits},{"acceleration_limits",after.jointAccelerationLimits}};
        for(std::size_t i=0;i<anchors.size();++i) {
            selected[i]["time_s"]=timed.points[anchors[i]].time;selected[i]["robot_solution"]=controls[i];
            if(fromCurrent) {
                const auto config=m710ControllerConfiguration(finalQs[i]);
                selected[i]["robot_solution"]["fanuc_configuration"]=config;
                selected[i]["source"]["configuration"]=config;
            }
            auto& layer=o.archive["candidate_layers"][i];bool found=false;
            for(std::size_t k=0;k<layer["poses"].size();++k)if(samePose(layer["poses"][k]["point"],selected[i])){layer["selected_pose"]=k;found=true;break;}
            if(!found)throw std::runtime_error("Selected pose was not retained in candidate pool");layer["selected_q_rad"]=controls[i]["q_rad"];
        }
        o.check();o.archive["points"]=selected;o.archive["joint_points"]=joints;o.archive["success"]=true;o.archive["qualified"]=true;o.archive["status"]="sampled_path_passed";
        o.archive["validation_scope"]="native CUDA IK; exact selected configurations; 1mm/1deg L sampling; OpenMP BVH chord replay; controller CNT not verified";
        o.save();o.stage("complete");return o.archive.dump();
    } catch(const std::exception& e) {
        o.archive["success"]=false;o.archive["qualified"]=false;o.archive["error"]=e.what();o.archive["status"]="unresolved";o.archive["cancelled"]=cancelled && cancelled();
        try{if(!fromCurrent && o.archive.contains("candidate_layers"))o.save();}catch(...){}
        return o.archive.dump();
    }
}

std::string importTrajectoryCandidateArchive(const std::string& serialized) {
    auto record=J::parse(serialized);detail::validateOptimizationArchive(record);
    record["qualified"]=false;record["success"]=false;record["status"]="imported_unverified";
    record["validation_status"]="imported_unverified";record.erase("joint_points");
    for(auto& p:record["points"])p.erase("robot_solution");
    for(auto& l:record["candidate_layers"]) {
        l.erase("selected_q_rad");
        for(auto& p:l["poses"]){if(p.contains("configurations") && !p["configurations"].empty())p["proposed_configurations"]=p["configurations"];p["configurations"]=J::array();p["state"]="requires_revalidation";}
    }
    return record.dump();
}
}
