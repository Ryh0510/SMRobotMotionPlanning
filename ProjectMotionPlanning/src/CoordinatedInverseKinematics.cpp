#include <ProjectMotionPlanning/CoordinatedInverseKinematics.h>
#include <Eigen/Dense>
#include <osqp.h>
#include <nlohmann/json.hpp>
#include <algorithm>
#include <cmath>
#include <limits>
#include <set>
#include <sstream>
#include <stdexcept>

#ifdef min
#undef min
#endif
#ifdef max
#undef max
#endif

namespace motion_planning {
namespace {
using Pose = Eigen::Isometry3d;
using Vector6 = Eigen::Matrix<double, 6, 1>;
bool rigid(const Pose& t) {
    return t.matrix().allFinite() && (t.linear().transpose()*t.linear()).isApprox(Eigen::Matrix3d::Identity(),1e-7)
        && std::abs(t.linear().determinant()-1) < 1e-7
        && t.matrix().row(3).isApprox(Eigen::RowVector4d(0,0,0,1),1e-10);
}
Eigen::Vector3d rotation(const Eigen::Matrix3d& r) {
    Eigen::AngleAxisd aa(r); return aa.angle()*aa.axis();
}
Vector6 errorAt(const Pose& current, const Pose& target) {
    Vector6 e;
    e.head<3>() = target.translation()-current.translation();
    e.tail<3>() = rotation(target.linear()*current.linear().transpose());
    return e;
}
Pose interpolate(const Pose& a, const Pose& b, double t) {
    Pose out = Pose::Identity();
    out.translation() = (1-t)*a.translation()+t*b.translation();
    out.linear() = Eigen::Quaterniond(a.linear()).slerp(t,Eigen::Quaterniond(b.linear())).toRotationMatrix();
    return out;
}
// Small dense Hessian, identity bound matrix. OSQP solves the actual constrained
// problem; this is not an unconstrained inverse followed by joint clamping.
class BoxQp {
public:
    std::string failure;
    ~BoxQp() { if(workspace) osqp_cleanup(workspace); }
    bool solve(const Eigen::MatrixXd& h, const Eigen::VectorXd& g,
        const Eigen::VectorXd& lower, const Eigen::VectorXd& upper, Eigen::VectorXd& step,
        const Eigen::MatrixXd* positionJacobian=nullptr,const Eigen::VectorXd* positionError=nullptr) {
        const int n = static_cast<int>(g.size());
        const int m=n+(positionJacobian?3:0);
        if(!workspace) {
            for(int c=0;c<n;++c) {
                hp.push_back(static_cast<c_int>(hx.size()));
                for(int r=0;r<=c;++r) { hi.push_back(r); hx.push_back(h(r,c)); }
                ap.push_back(static_cast<c_int>(ax.size())); ai.push_back(c); ax.push_back(1);
                if(positionJacobian) for(int row=0;row<3;++row) {
                    ai.push_back(n+row);ax.push_back((*positionJacobian)(row,c));
                }
            }
            hp.push_back(static_cast<c_int>(hx.size())); ap.push_back(static_cast<c_int>(ax.size()));
            gradient.resize(n); lo.resize(m); up.resize(m);
        } else {
            std::size_t k=0;
            for(int c=0;c<n;++c) for(int r=0;r<=c;++r) hx[k++]=h(r,c);
            if(positionJacobian) for(int c=0;c<n;++c) for(int row=0;row<3;++row)
                ax[c*4+1+row]=(*positionJacobian)(row,c);
        }
        for(int i=0;i<n;++i) { gradient[i]=g[i]; lo[i]=lower[i]; up[i]=upper[i]; }
        if(positionError) for(int row=0;row<3;++row) lo[n+row]=up[n+row]=(*positionError)[row];
        if(!workspace) {
            csc p{}, a{};
            p.m=n; p.n=n; p.nz=-1; p.nzmax=static_cast<c_int>(hx.size()); p.p=hp.data(); p.i=hi.data(); p.x=hx.data();
            a.m=m; a.n=n; a.nz=-1; a.nzmax=static_cast<c_int>(ax.size()); a.p=ap.data(); a.i=ai.data(); a.x=ax.data();
            OSQPData data{}; data.n=n; data.m=m; data.P=&p; data.A=&a;
            data.q=gradient.data(); data.l=lo.data(); data.u=up.data();
            OSQPSettings settings; osqp_set_default_settings(&settings);
            settings.verbose=0; settings.polish=1; settings.max_iter=4000;
            settings.eps_abs=1e-9; settings.eps_rel=1e-8;
            if(osqp_setup(&workspace,&data,&settings)!=0 || !workspace) return false;
        } else if(osqp_update_P(workspace,hx.data(),nullptr,static_cast<c_int>(hx.size()))!=0 ||
            (positionJacobian && osqp_update_A(workspace,ax.data(),nullptr,static_cast<c_int>(ax.size()))!=0) ||
            osqp_update_lin_cost(workspace,gradient.data())!=0 || osqp_update_bounds(workspace,lo.data(),up.data())!=0) return false;
        const auto solveStatus=osqp_solve(workspace);
        // The secondary orientation objective may stop before OSQP's strict
        // dual tolerance. A feasible descent candidate is still usable: verify
        // every bound and position equality below, then the nonlinear line search.
        const bool secondaryCandidate=positionJacobian && workspace->info &&
            (workspace->info->status_val==OSQP_SOLVED_INACCURATE || workspace->info->status_val==OSQP_MAX_ITER_REACHED) &&
            workspace->info->dua_res<=1e-6;
        if(solveStatus!=0 || !workspace->info || !workspace->solution ||
            (workspace->info->status_val!=OSQP_SOLVED && !secondaryCandidate)) {
            failure="return="+std::to_string(solveStatus);
            if(workspace->info) failure+="; status="+std::string(workspace->info->status)+
                "; iterations="+std::to_string(workspace->info->iter)+
                "; primal_residual="+std::to_string(workspace->info->pri_res)+
                "; dual_residual="+std::to_string(workspace->info->dua_res);
            return false;
        }
        step.resize(n);
        for(int i=0;i<n;++i) {
            const double v=workspace->solution->x[i];
            if(!std::isfinite(v) || v<lower[i]-1e-7 || v>upper[i]+1e-7) {
                failure="Invalid QP step at coordinate "+std::to_string(i+1);return false;
            }
            step[i]=std::clamp(v,lower[i],upper[i]); // numerical feasibility tolerance only
        }
        if(positionJacobian && ((*positionJacobian)*step-*positionError).norm()>1e-7) {
            failure="Position equality residual exceeds numerical tolerance";return false;
        }
        return true;
    }
private:
    OSQPWorkspace* workspace=nullptr;
    std::vector<c_int> hp,hi,ap,ai;
    std::vector<c_float> hx,ax,gradient,lo,up;
};
struct Sample {
    Pose target = Pose::Identity();
    std::vector<double> external;
    double time=0;
    std::size_t source=0;
};
struct Solver {
    const CoordinatedIkModel& model;
    const CoordinatedIkOptions& options;
    CoordinatedIkResult& result;
    Pose referenceWorkpiece;
    BoxQp qp;
    std::vector<std::vector<double>> configurations;
    std::vector<Sample> samples;
    bool deviceDisabled=false,deviceValidated=false;
    bool cancelled() const { return options.cancelled && options.cancelled(); }
    Pose current(const std::vector<double>& q) const {
        const auto frames=model.forward(q);
        if(!rigid(frames.worldTcp) || !rigid(frames.worldWorkpiece)) throw std::runtime_error("Nonrigid model FK");
        return options.targetFrame==CoordinatedTargetFrame::World ? frames.worldTcp :
            Pose(frames.worldWorkpiece.inverse()*frames.worldTcp);
    }
    double cost(Vector6 e) const {
        e.tail<3>() *= options.orientationLength; return e.squaredNorm();
    }
    std::vector<double> solvePose(const Sample& sample, std::vector<double> q, bool first, double stepLimit=-1) {
        const int n=static_cast<int>(q.size());
        const auto previous=q;
        if(stepLimit<=0) stepLimit=options.maxJointStep;
        const bool constrained=options.externalPolicy!=ExternalAxisPolicy::Free;
        const bool positionPriority=options.orientationPolicy==CoordinatedOrientationPolicy::PositionPriority;
        if(first && positionPriority) {
            auto exactOptions=options;exactOptions.orientationPolicy=CoordinatedOrientationPolicy::Exact;
            Solver exact{model,exactOptions,result,referenceWorkpiece};
            try {return exact.solvePose(sample,q,true);}
            catch(const std::runtime_error&) {if(cancelled()) throw;}
        }
        if(constrained) for(std::size_t j=model.armJointCount;j<q.size();++j)
            q[j]=sample.external[j-model.armJointCount];
        for(int iteration=0;iteration<options.maxIterations;++iteration) {
            if(cancelled()) throw std::runtime_error("Cancelled");
            const auto pose=current(q);
            const auto error=errorAt(pose,sample.target);
            if(error.head<3>().norm()<=options.positionTolerance && error.tail<3>().norm()<=options.orientationTolerance) return q;
            Eigen::MatrixXd jacobian(6,n);
            std::vector<std::vector<double>> perturbations;
            for(int j=0;j<n;++j) {
                auto p=q,m=q;
                p[j]=std::min(model.bounds[j].upper,q[j]+1e-6);
                m[j]=std::max(model.bounds[j].lower,q[j]-1e-6);
                perturbations.push_back(p);perturbations.push_back(m);
            }
            std::vector<CoordinatedFrames> deviceFrames;
            if(options.useGpu && model.deviceForward && !deviceDisabled) try {
                deviceFrames=model.deviceForward(perturbations);
                if(deviceFrames.size()!=perturbations.size())throw std::runtime_error("CUDA FK batch size mismatch");
                for(std::size_t k=0;k<deviceFrames.size();++k) {
                    const auto& f=deviceFrames[k];
                    if(!rigid(f.worldTcp) || !rigid(f.worldWorkpiece))throw std::runtime_error("Invalid CUDA FK pose");
                    if(!deviceValidated) {
                        const auto native=model.forward(perturbations[k]);
                        if(!f.worldTcp.matrix().isApprox(native.worldTcp.matrix(),1e-11) ||
                            !f.worldWorkpiece.matrix().isApprox(native.worldWorkpiece.matrix(),1e-11))
                            throw std::runtime_error("CUDA FK does not match native model");
                    }
                }
                deviceValidated=true;++result.gpuBatches;result.kinematicsBackend="cuda_fk_cpu_qp";
            } catch(const std::exception& e) {
                deviceDisabled=true;deviceFrames.clear();result.kinematicsBackend="cpu_fallback";
                result.diagnostics.push_back({"coordinated_gpu_fallback",e.what()});
            }
            const auto evaluated=[&](int k) -> Pose {
                if(deviceFrames.empty())return current(perturbations[k]);
                const auto& f=deviceFrames[k];
                return options.targetFrame==CoordinatedTargetFrame::World?f.worldTcp:Pose(f.worldWorkpiece.inverse()*f.worldTcp);
            };
            for(int j=0;j<n;++j) {
                if(constrained && static_cast<std::size_t>(j)>=model.armJointCount) { jacobian.col(j).setZero(); continue; }
                // One-sided differences at bounds never evaluate outside physical travel.
                const double plus=std::min(model.bounds[j].upper,q[j]+1e-6);
                const double minus=std::max(model.bounds[j].lower,q[j]-1e-6);
                const auto fp=evaluated(2*j), fm=evaluated(2*j+1);
                jacobian.col(j).head<3>()=(fp.translation()-fm.translation())/(plus-minus);
                jacobian.col(j).tail<3>()=rotation(fp.linear()*fm.linear().transpose())/(plus-minus);
            }
            Vector6 weighted=error;
            const Eigen::MatrixXd positionJacobian=jacobian.topRows(3);
            Eigen::VectorXd positionError=error.head<3>();
            if(positionPriority && positionError.norm()>.01) positionError*=.01/positionError.norm();
            weighted.tail<3>()*=options.orientationLength;
            jacobian.bottomRows(3)*=options.orientationLength;
            Eigen::MatrixXd h=jacobian.transpose()*jacobian;
            Eigen::VectorXd g=-jacobian.transpose()*weighted, lower(n),upper(n);
            for(int j=0;j<n;++j) {
                const double w=(positionPriority?std::max(options.regularization,1e-4):options.regularization)*
                    (static_cast<std::size_t>(j)<model.armJointCount?1:options.externalMotionWeight);
                h(j,j)+=w;
                g[j]+=w*(q[j]-previous[j]);
                if(positionPriority && static_cast<std::size_t>(j)<model.armJointCount) {
                    const double halfRange=(model.bounds[j].upper-model.bounds[j].lower)*.5;
                    const double midpoint=(model.bounds[j].upper+model.bounds[j].lower)*.5;
                    // A weak comfort bias uses redundancy before a wrist reaches
                    // its stop; orientation remains the dominant soft objective.
                    g[j]+=w*.05*(q[j]-midpoint)/halfRange;
                }
                double low=model.bounds[j].lower, high=model.bounds[j].upper;
                if(!first) { low=std::max(low,previous[j]-stepLimit); high=std::min(high,previous[j]+stepLimit); }
                lower[j]=std::max(low-q[j],-options.trustRegion);
                upper[j]=std::min(high-q[j],options.trustRegion);
                if(constrained && static_cast<std::size_t>(j)>=model.armJointCount) lower[j]=upper[j]=0;
                if(lower[j]>upper[j]) throw std::runtime_error("Infeasible step bounds");
            }
            Eigen::VectorXd step;
            if(!qp.solve(h,g,lower,upper,step,positionPriority?&positionJacobian:nullptr,
                positionPriority?&positionError:nullptr)) {
                if(positionPriority && error.head<3>().norm()<=options.positionTolerance*.5) return q;
                throw std::runtime_error("Constrained QP failed: "+qp.failure+failureDetails(q,sample));
            }
            bool accepted=false;
            for(double alpha=1;alpha>=1.0/128;alpha*=.5) {
                auto trial=q;
                for(int j=0;j<n;++j) trial[j]+=alpha*step[j];
                const auto trialError=errorAt(current(trial),sample.target);
                const bool improves=positionPriority ?
                    (error.head<3>().norm()>options.positionTolerance*.5 ?
                        trialError.head<3>().norm()<error.head<3>().norm() :
                        trialError.head<3>().norm()<=options.positionTolerance*.5 && cost(trialError)<cost(error)) :
                    cost(trialError)<cost(error);
                if(improves) { q=std::move(trial); accepted=true; break; }
            }
            if(positionPriority && !accepted && error.head<3>().norm()<=options.positionTolerance*.5) return q;
            if(!accepted) throw std::runtime_error("Local IK stalled"+failureDetails(q,sample));
        }
        if(positionPriority && errorAt(current(q),sample.target).head<3>().norm()<=options.positionTolerance*.5) return q;
        throw std::runtime_error("IK iteration limit"+failureDetails(q,sample));
    }
    std::string failureDetails(const std::vector<double>& q,const Sample& sample) const {
        const auto e=errorAt(current(q),sample.target);
        nlohmann::json joints=nlohmann::json::object(),limits=nlohmann::json::array();
        for(std::size_t j=0;j<q.size();++j) {
            joints[model.jointNames[j]]=q[j];
            if(std::min(q[j]-model.bounds[j].lower,model.bounds[j].upper-q[j])<.0174533)
                limits.push_back(model.jointNames[j]);
        }
        return "; position_error_mm="+std::to_string(e.head<3>().norm()*1000)+
            "; orientation_error_deg="+std::to_string(e.tail<3>().norm()*180/std::acos(-1.0))+
            "; near_limits="+limits.dump()+"; joints_rad="+joints.dump();
    }
    Sample halfway(const Sample& a,const Sample& b) const {
        auto s=b; s.target=interpolate(a.target,b.target,.5); s.time=(a.time+b.time)/2;
        for(std::size_t i=0;i<s.external.size();++i) s.external[i]=(a.external[i]+b.external[i])/2;
        return s;
    }
    void append(const Sample& s,const std::vector<double>& q) {
        if(configurations.size()>=options.maxSamples) throw std::runtime_error("Generated sample budget exceeded");
        if(options.validateState) {
            const auto valid=options.validateState(q);
            if(!valid.valid) throw std::runtime_error("State validation: "+valid.message);
        }
        if(!configurations.empty() && options.validateMotion) {
            const auto valid=options.validateMotion(configurations.back(),q);
            if(!valid.valid) throw std::runtime_error("Motion validation: "+valid.message);
        }
        const auto error=errorAt(current(q),s.target);
        result.maxPositionError=std::max(result.maxPositionError,error.head<3>().norm());
        result.maxOrientationError=std::max(result.maxOrientationError,error.tail<3>().norm());
        configurations.push_back(q); samples.push_back(s);
    }
    void advance(const Sample& a,const Sample& b,int depth=0) {
        if(cancelled()) throw std::runtime_error("Cancelled");
        const auto previous=configurations.back();
        std::vector<double> q;
        bool refine=false;
        std::string reason;
        double interpolationPositionError=0,interpolationOrientationError=0;
        try { q=solvePose(b,previous,false,
            options.orientationPolicy==CoordinatedOrientationPolicy::PositionPriority?
                std::ldexp(options.maxJointStep,-depth):options.maxJointStep); }
        catch(const std::runtime_error& error) { if(cancelled()) throw; refine=true;reason=error.what(); }
        if(!refine) {
            for(double t : {.25,.5,.75}) {
                auto check=previous;
                for(std::size_t j=0;j<q.size();++j) check[j]=(1-t)*previous[j]+t*q[j];
                const auto e=errorAt(current(check),interpolate(a.target,b.target,t));
                interpolationPositionError=std::max(interpolationPositionError,e.head<3>().norm());
                interpolationOrientationError=std::max(interpolationOrientationError,e.tail<3>().norm());
                if(e.head<3>().norm()>options.positionTolerance ||
                    (options.orientationPolicy==CoordinatedOrientationPolicy::Exact && e.tail<3>().norm()>options.orientationTolerance)) {
                    refine=true;reason="Joint interpolation exceeds Cartesian tolerance: position_error_mm="+
                        std::to_string(e.head<3>().norm()*1000)+"; orientation_error_deg="+
                        std::to_string(e.tail<3>().norm()*180/std::acos(-1.0));
                }
            }
        }
        if(refine) {
            if(depth>=12) throw std::runtime_error("Continuation/interpolation failed after adaptive subdivision: "+reason);
            const auto mid=halfway(a,b);
            advance(a,mid,depth+1); advance(mid,b,depth+1);
        } else {
            append(b,q);
            result.maxPositionError=std::max(result.maxPositionError,interpolationPositionError);
            result.maxOrientationError=std::max(result.maxOrientationError,interpolationOrientationError);
        }
    }
};
}

CoordinatedIkResult CoordinatedTrajectoryInverseKinematics::solve(const StoredMotionPlan& source,
    const CoordinatedIkModel& model,const CoordinatedIkOptions& options) {
    CoordinatedIkResult result;
    auto fail=[&](const std::string& message) {
        result.success=false; result.plan=StoredMotionPlan{};
        result.cancelled=options.cancelled && options.cancelled();
        result.message=message;
        result.diagnostics.push_back({result.cancelled?"cancelled":"coordinated_ik_failed",message});
    };
    try {
        const auto n=model.jointNames.size(), externalCount=n-model.armJointCount;
        if(!model.forward || model.robotId.empty() || n<7 || model.armJointCount<6 || model.armJointCount>=n ||
            model.bounds.size()!=n || model.seed.size()!=n || source.cartesianControlPoints.empty())
            throw std::invalid_argument("Incomplete coordinated model or empty Cartesian trajectory");
        if(!source.robotId.empty() && source.robotId!=model.robotId) throw std::invalid_argument("Trajectory robot binding mismatch");
        std::set<std::string> names;
        for(std::size_t j=0;j<n;++j) {
            const auto& b=model.bounds[j];
            if(model.jointNames[j].empty() || !names.insert(model.jointNames[j]).second ||
                !std::isfinite(b.lower) || !std::isfinite(b.upper) || b.lower>=b.upper ||
                !std::isfinite(model.seed[j]) || model.seed[j]<b.lower || model.seed[j]>b.upper)
                throw std::invalid_argument("Invalid name, bounds or start coordinate at joint "+std::to_string(j+1));
        }
        for(double v : {options.positionTolerance,options.orientationTolerance,options.maxTranslationStep,
            options.maxRotationStep,options.maxJointStep,options.trustRegion,options.orientationLength,
            options.regularization,options.externalMotionWeight,options.fallbackVelocity,options.fallbackAcceleration})
            if(!std::isfinite(v) || v<=0) throw std::invalid_argument("Solver parameters must be finite and positive");
        if(options.maxIterations<=0 || !options.maxSamples) throw std::invalid_argument("Invalid iteration/sample budget");
        const auto& points=source.cartesianControlPoints.points;
        if(options.externalPolicy==ExternalAxisPolicy::Prescribed && options.externalPositions.size()!=points.size())
            throw std::invalid_argument("Prescribed external angles require one row per source point");
        for(std::size_t i=0;i<points.size();++i) {
            result.failedSourcePoint=i;
            if(!rigid(points[i].tcpPose) || !std::isfinite(points[i].time) || (i && points[i].time<=points[i-1].time))
                throw std::invalid_argument("Source poses must be rigid with strictly increasing finite timestamps");
            if(options.externalPolicy==ExternalAxisPolicy::Prescribed) {
                const auto& ext=options.externalPositions[i];
                if(ext.size()!=externalCount) throw std::invalid_argument("External angle column mismatch");
                for(std::size_t j=0;j<ext.size();++j)
                    if(!std::isfinite(ext[j]) || ext[j]<model.bounds[model.armJointCount+j].lower || ext[j]>model.bounds[model.armJointCount+j].upper)
                        throw std::invalid_argument("Prescribed external angle outside travel bounds");
            }
        }
        const auto initialFrames=model.forward(model.seed);
        if(!rigid(initialFrames.worldTcp) || !rigid(initialFrames.worldWorkpiece)) throw std::invalid_argument("Invalid model frames");
        Solver solver{model,options,result,initialFrames.worldWorkpiece};
        std::vector<Sample> targets;
        for(std::size_t i=0;i<points.size();++i) {
            Sample s; s.target=points[i].tcpPose; s.source=i; s.time=points[i].time-points[0].time;
            if(options.targetFrame==CoordinatedTargetFrame::WorldAtReference) s.target=initialFrames.worldWorkpiece.inverse()*s.target;
            s.external=options.externalPolicy==ExternalAxisPolicy::Prescribed ? options.externalPositions[i] :
                std::vector<double>(model.seed.begin()+model.armJointCount,model.seed.end());
            targets.push_back(std::move(s));
        }
        if(solver.cancelled()) throw std::runtime_error("Cancelled");
        result.failedSourcePoint=0;
        solver.append(targets.front(),solver.solvePose(targets.front(),model.seed,true));
        for(std::size_t i=1;i<targets.size();++i) {
            result.failedSourcePoint=i;
            const auto& a=targets[i-1]; const auto& b=targets[i];
            const double distance=(a.target.translation()-b.target.translation()).norm();
            const double angle=rotation(b.target.linear()*a.target.linear().transpose()).norm();
            double subdivisions=std::max({1.0,std::ceil(distance/options.maxTranslationStep),std::ceil(angle/options.maxRotationStep)});
            if(options.externalPolicy==ExternalAxisPolicy::Prescribed)
                for(std::size_t j=0;j<externalCount;++j) subdivisions=std::max(subdivisions,std::ceil(std::abs(b.external[j]-a.external[j])/options.maxJointStep));
            if(subdivisions>static_cast<double>(options.maxSamples)) throw std::runtime_error("Segment exceeds sample budget");
            auto previous=a;
            for(std::size_t k=1;k<=static_cast<std::size_t>(subdivisions);++k) {
                const double t=k/subdivisions;
                auto s=b; s.target=interpolate(a.target,b.target,t); s.time=(1-t)*a.time+t*b.time;
                for(std::size_t j=0;j<externalCount;++j) s.external[j]=(1-t)*a.external[j]+t*b.external[j];
                solver.advance(previous,s); previous=s;
            }
            if(options.progress) options.progress(i+1,points.size());
        }
        result.plan=source;
        result.plan.id=source.id+"_coordinated"; result.plan.name=source.name+" [coordinated QP]";
        result.plan.robotId=model.robotId; result.plan.jointNames=model.jointNames;
        auto& trajectory=result.plan.trajectory;
        trajectory.points.clear(); trajectory.name=result.plan.name;
        trajectory.interpolation=robottrajectory::TrajectoryInterpolation::Linear;
        // Output Cartesian rows are actual WORLD TCP poses, aligned one-for-one
        // with generated q samples. Original workpiece targets remain in source.
        auto& cartesian=result.plan.cartesianControlPoints;
        cartesian.points.clear(); cartesian.name=trajectory.name;
        cartesian.interpolation=robottrajectory::TrajectoryInterpolation::Linear;
        for(std::size_t i=0;i<solver.samples.size();++i) {
            robottrajectory::TimedJointPoint joint;
            joint.time=solver.samples[i].time; joint.q=solver.configurations[i];
            trajectory.points.push_back(joint);
            robottrajectory::TimedCartesianPoint pose;
            pose.time=joint.time; pose.tcpPose=model.forward(joint.q).worldTcp;
            cartesian.points.push_back(pose);
        }
        // Uniform slowdown preserves the geometric path and every unwrapped axis.
        // These are discrete velocity/acceleration checks for preview, not a C2
        // hardware-controller trajectory or a continuous acceleration certificate.
        bool defaults=false;
        for(std::size_t j=0;j<n;++j) {
            const auto& bound=model.bounds[j];
            const double vmax=std::isfinite(bound.maxVelocity) && bound.maxVelocity>0?bound.maxVelocity:options.fallbackVelocity;
            const double amax=std::isfinite(bound.maxAcceleration) && bound.maxAcceleration>0?bound.maxAcceleration:options.fallbackAcceleration;
            defaults |= bound.maxVelocity<=0 || !std::isfinite(bound.maxVelocity) || bound.maxAcceleration<=0 || !std::isfinite(bound.maxAcceleration);
            double previousV=0,previousDt=0;
            for(std::size_t i=1;i<trajectory.points.size();++i) {
                const auto& a=trajectory.points[i-1]; const auto& b=trajectory.points[i];
                const double dt=b.time-a.time;
                if(dt<=1e-12) throw std::runtime_error("Generated timestamps are too close");
                const double v=(b.q[j]-a.q[j])/dt;
                result.timeScale=std::max(result.timeScale,std::abs(v)/vmax);
                const double acceleration=2*std::abs(v-previousV)/(dt+previousDt);
                result.timeScale=std::max(result.timeScale,std::sqrt(acceleration/amax));
                if(i+1==trajectory.points.size()) result.timeScale=std::max(result.timeScale,std::sqrt(2*std::abs(v)/(dt*amax)));
                previousV=v; previousDt=dt;
            }
        }
        if(!std::isfinite(result.timeScale)) throw std::runtime_error("Invalid retiming scale");
        for(auto& p:trajectory.points) p.time*=result.timeScale;
        for(auto& p:cartesian.points) p.time*=result.timeScale;
        result.collisionChecked=bool(options.validateState) && bool(options.validateMotion);
        result.orientationAdjusted=options.orientationPolicy==CoordinatedOrientationPolicy::PositionPriority &&
            result.maxOrientationError>options.orientationTolerance;
        auto metadata=nlohmann::json{{"solver","coordinated_qp"},{"version",1},
            {"coordinateConvention","model"},{"cartesianFrame","world"},{"sourcePlanId",source.id},
            {"inputFrame",options.targetFrame==CoordinatedTargetFrame::Workpiece?"workpiece":options.targetFrame==CoordinatedTargetFrame::World?"world":"world_at_reference"},
            {"tcpLink",model.tcpLink},{"workpieceLink",model.workpieceLink},{"armJointCount",model.armJointCount},
            {"externalPolicy",options.externalPolicy==ExternalAxisPolicy::Free?"free":options.externalPolicy==ExternalAxisPolicy::Fixed?"fixed":"prescribed"},
            {"timeScale",result.timeScale},{"collisionChecked",result.collisionChecked},{"timing","discrete_preview"}};
        metadata["orientationPolicy"]=options.orientationPolicy==CoordinatedOrientationPolicy::Exact?"exact":"position_priority";
        metadata["orientationAdjusted"]=result.orientationAdjusted;
        metadata["maxOrientationDeviationRad"]=result.maxOrientationError;
        metadata["kinematicsBackend"]=result.kinematicsBackend;
        metadata["gpuBatches"]=result.gpuBatches;
        auto stored = nlohmann::json::parse(source.optimizationMetadata, nullptr, false);
        if (!stored.is_object()) stored = nlohmann::json::object();
        stored["coordinated_ik"] = std::move(metadata);
        result.plan.optimizationMetadata = stored.dump();
        if(defaults) result.diagnostics.push_back({"preview_dynamic_defaults","Missing dynamic limits use explicit preview defaults; controller timing is not certified"});
        if(!result.collisionChecked) result.diagnostics.push_back({"collision_not_checked","No complete scene collision validation; kinematic preview only"});
        result.success=true;
        std::ostringstream message;
        message<<"Coordinated QP: "<<points.size()<<" source poses, "<<trajectory.points.size()<<" samples, "<<n<<" axes; max error "
            <<result.maxPositionError*1000<<" mm / "<<result.maxOrientationError*180/3.141592653589793<<" deg. "
            <<(result.collisionChecked?"Scene validation passed.":"Kinematic preview; collision not checked.");
        result.message=message.str();
    } catch(const std::exception& e) { fail(e.what()); }
    catch(...) { fail("Unexpected coordinated IK failure"); }
    return result;
}
}
