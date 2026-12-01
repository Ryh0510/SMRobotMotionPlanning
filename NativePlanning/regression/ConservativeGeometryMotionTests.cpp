#include <NativePlanning/ProjectMotionPlanning/ConservativeGeometryMotion.h>
#include <Collision/CollisionGeometryBuilder.h>
#include <cmath>
#include <iostream>
#include <random>
#include <stdexcept>

using namespace collision;
using namespace rws_native_planning;
namespace {
void require(bool ok,const char* message) {if(!ok) throw std::runtime_error(message);}
CollisionMotionSnapshot spheres(double radius=1) {
    CollisionMotionSnapshot s;s.revision="fixed-test-scene";
    for(int i=0;i<2;++i) {
        CollisionGeometrySetEntry e;e.key=i+1;e.info.object=i+1;
        e.geometry=CollisionGeometryBuilder::buildSphere(radius);s.objects.push_back(e);
    }
    s.pairs={{0,1}};return s;
}
CollisionPathEvaluator move(double x,double y,double travel) {
    return [=](double t,std::vector<Transform3>& world,std::string&) {
        world.assign(2,Transform3::Identity());world[0].translation()=Vec3(x+travel*t,y,0);return true;
    };
}
}
int main() {try {
    const auto s=spheres();const auto fixed=move(1.5,1.5,0);
    // Both AABBs overlap although the actual spheres are 0.1213 m apart.
    const auto baseline=CollisionMotionQuery::path(s,fixed,{0,0});
    require(baseline.verdict==MotionVerdict::Indeterminate,"Baseline AABB limitation no longer reproduces");
    const auto zero=queryConservativeGeometryPath(s,fixed,{0,0});
    require(zero.status==CollisionStatus::Success && zero.verdict==MotionVerdict::Clear &&
        zero.evaluations==1 && zero.pairTests==1 && zero.revision==s.revision,"Safe zero motion must be certified by real distance");
    require(queryConservativeGeometryPath(s,move(1.5,1.5,.02),{.02,0}).verdict==MotionVerdict::Clear,"Short safe moving segment");
    require(queryConservativeGeometryPath(s,move(-3,0,6),{6,0}).verdict==MotionVerdict::Collision,"Safe endpoints do not certify a colliding middle");
    const auto thin=spheres(.05);
    const auto quarter=queryConservativeGeometryPath(thin,move(-1.5,0,6),{6,0});
    require(quarter.verdict==MotionVerdict::Collision && std::abs(quarter.hitParameter-.25)<1e-12,"Must subdivide when root midpoint alone is safe");
    MotionQueryRequest clearance;clearance.clearance=.15;
    require(queryConservativeGeometryPath(s,fixed,{0,0},clearance).verdict==MotionVerdict::Collision,"Minimum clearance retained");
    clearance.clearance=.1;
    require(queryConservativeGeometryPath(s,fixed,{0,0},clearance).verdict==MotionVerdict::Clear,"Safe positive clearance");
    MotionQueryRequest budget;budget.maxEvaluations=1;
    require(queryConservativeGeometryPath(thin,move(-1.5,0,6),{6,0},budget).verdict==MotionVerdict::Indeterminate,"Budget cannot create a certificate");
    budget.maxEvaluations=0;
    require(queryConservativeGeometryPath(s,fixed,{0,0},budget).verdict==MotionVerdict::Indeterminate,"Zero evaluation budget");
    budget={};budget.maxPairTests=0;
    require(queryConservativeGeometryPath(s,fixed,{0,0},budget).verdict==MotionVerdict::Indeterminate,"Zero geometry budget with overlapping AABBs");
    budget={};budget.cancelled=[](){return true;};
    const auto cancelled=queryConservativeGeometryPath(s,fixed,{0,0},budget);
    require(cancelled.verdict==MotionVerdict::Indeterminate && !cancelled.evaluations,"Cancellation wins before evaluation");
    require(queryConservativeGeometryPath(s,fixed,{-1,0}).status==CollisionStatus::InvalidInput,"Reject negative motion bound");
    auto missing=s;missing.pairs.clear();
    require(queryConservativeGeometryPath(missing,fixed,{0,0}).status!=CollisionStatus::Success,"Missing pair coverage cannot pass");
    missing=s;missing.pairs={{0,2}};
    require(queryConservativeGeometryPath(missing,fixed,{0,0}).status==CollisionStatus::InvalidInput,"Reject invalid pair index");
    missing=s;missing.objects[0].geometry.reset();
    require(queryConservativeGeometryPath(missing,fixed,{0,0}).status==CollisionStatus::InvalidInput,"Reject missing geometry");
    const auto failed=[](double,std::vector<Transform3>&,std::string& e){e="intentional failure";return false;};
    require(queryConservativeGeometryPath(s,failed,{0,0}).status==CollisionStatus::BackendError,"Evaluator failure cannot pass");
    const auto invalid=[](double,std::vector<Transform3>& w,std::string&){w.assign(2,Transform3::Identity());w[0].linear()(0,0)=2;return true;};
    require(queryConservativeGeometryPath(s,invalid,{0,0}).status==CollisionStatus::InvalidInput,"Nonrigid transforms rejected");
    missing=s;missing.objects[0].group=0;missing.objects[0].mask=0;
    require(queryConservativeGeometryPath(missing,fixed,{0,0}).verdict==MotionVerdict::Indeterminate,"Filtered-out distance pair cannot pass by infinity");
    auto multi=s;multi.objects.push_back(s.objects[1]);multi.objects.back().key=3;multi.objects.back().info.object=3;multi.pairs={{0,1},{0,2}};
    const auto multiple=[](double,std::vector<Transform3>& w,std::string&){w.assign(3,Transform3::Identity());w[0].translation()=Vec3(5,0,0);w[2].translation()=Vec3(5,0,0);return true;};
    require(queryConservativeGeometryPath(multi,multiple,{0,0,0}).verdict==MotionVerdict::Collision,"Every effective pair must be covered");
    const auto orbit=[](double t,std::vector<Transform3>& w,std::string&){
        w.assign(2,Transform3::Identity());
        w[0].translation()=Vec3(std::cos(t*2*std::acos(-1.0)),std::sin(t*2*std::acos(-1.0)),0);
        w[1].translation()=Vec3(0,1,0);return true;
    };
    require(queryConservativeGeometryPath(thin,orbit,{2*std::acos(-1.0),0}).verdict==MotionVerdict::Collision,
        "Equal endpoint poses do not imply zero motion; use the supplied path bound");
    std::mt19937 random(72819);std::uniform_real_distribution<double> uniform(-4,4);
    for(int i=0;i<200;++i) {
        const Vec3 a(uniform(random),uniform(random),0),b(uniform(random),uniform(random),0);
        const Vec3 delta=b-a;
        const double t=std::clamp(-a.dot(delta)/delta.squaredNorm(),0.,1.);
        const double minimum=(a+t*delta).norm()-2;
        const auto straight=[=](double u,std::vector<Transform3>& w,std::string&){
            w.assign(2,Transform3::Identity());w[0].translation()=a+u*delta;return true;
        };
        MotionQueryRequest options;options.clearance=.03;
        const auto actual=queryConservativeGeometryPath(s,straight,{delta.norm(),0},options);
        require(actual.status==CollisionStatus::Success,"Analytic sphere control has no backend errors");
        if(actual.verdict==MotionVerdict::Clear) require(minimum>.03,"Clear must agree with analytic whole-segment clearance");
        if(actual.verdict==MotionVerdict::Collision) require(minimum<=.03+1e-9,"Collision must agree with analytic whole-segment clearance");
    }
    std::cout<<"Conservative geometry motion: 20 regression cases and 200 analytic segment controls passed\n";return 0;
}catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}}
