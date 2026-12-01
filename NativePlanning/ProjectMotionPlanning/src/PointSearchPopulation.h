#pragma once
#include <Eigen/Dense>
#include <Eigen/Eigenvalues>
#include <algorithm>
#include <array>
#include <vector>
#include <string>
#include <cmath>
#include <utility>
#include <set>
#include <cstdint>
#include <stdexcept>

namespace rws_native_planning {
// Only the failing constraint's own measurements may rank an infeasible state.
inline bool isVirtualBaffleFailure(const std::string& reason) {
    return reason.rfind("virtual_baffle",0)==0;
}
inline double pointSearchRank(bool valid,const std::string& reason,double distance) {
    if(valid)return 2.0+(std::isfinite(distance)?std::clamp(distance,0.0,1.0):0.0);
    if(isVirtualBaffleFailure(reason) || reason=="state_in_collision")return -1.0;
    // Noncollision failures have no measured gradient in this search space.
    return -2.0;
}
class PointSearchSchedule {
public:
    explicit PointSearchSchedule(int first,int previous=0):active(first){(void)previous;}
    int begin() const { return active; }
    void feedback(bool improved) { (void)improved; }
private:
    const int active;

};
// Normalized rotation vector (unit ball) and distance ([-1,1]).
// No fitness is invented here: the caller supplies full IK/collision results.
template<int D=4> class BasicPointSearchPopulation {
public:
    using X = Eigen::Matrix<double,D,1>;
    using Matrix = Eigen::Matrix<double,D,D>;
    struct Fitness {
        double rank=-2, depth=0; bool hasDepth=false;
        bool better(const Fitness& b) const {
            if(rank!=b.rank)return rank>b.rank;
            if(hasDepth!=b.hasDepth)return hasDepth; // Prefer measured evidence, never a fabricated depth.
            return hasDepth && b.hasDepth && depth<b.depth;
        }
    };
    BasicPointSearchPopulation(unsigned seed,const X& start,int batchSize=24,bool feasibleOnly=false,bool positionBox=false):N(std::clamp(batchSize,4,5000)),mu(N/2),mean(repair(start,positionBox)),feasibleOnly(feasibleOnly),positionBox(positionBox) {
        (void)seed;
        for(int i=0;i<N;++i) {
            X x=i==0?mean:exploration(static_cast<std::uint64_t>(i)+1,D==7,positionBox);
            population.push_back(x);fitness.push_back(Fitness{});
        }
    }
    static X repair(X x,bool positionBox=false) {
        const double n=x.template head<3>().norm();if(n>1)x.template head<3>()/=n;
        for(int j=3;j<D;++j)x[j]=std::clamp(x[j],-1.0,1.0);
        if constexpr(D==7){const double t=x.template tail<3>().norm();if(!positionBox && t>1)x.template tail<3>()/=t;}
        return x;
    }
    // Uniform in normalized rotation-vector volume, distance interval and
    // authorized translation volume; prime-base Halton avoids boundary pileup.
    static X exploration(std::uint64_t n,bool transition=false,bool positionBox=false) {
        const auto radical=[](std::uint64_t value,unsigned base){double x=0,f=1;while(value){f/=base;x+=f*(value%base);value/=base;}return x;};
        const auto ball=[&](unsigned a,unsigned b,unsigned c) {
            const double z=2*radical(n,a)-1,phi=2*std::acos(-1.)*radical(n,b),r=std::cbrt(radical(n,c));
            return Eigen::Vector3d(r*std::sqrt(std::max(0.,1-z*z))*std::cos(phi),r*std::sqrt(std::max(0.,1-z*z))*std::sin(phi),r*z);
        };
        X x=X::Zero();x.template head<3>()=ball(2,3,5);x[3]=2*radical(n,7)-1;
        if constexpr(D==7)if(transition) {
            if(positionBox){x[4]=2*radical(n,11)-1;x[5]=2*radical(n,13)-1;x[6]=2*radical(n,17)-1;}
            else x.template tail<3>()=ball(11,13,17);
        }
        return x;
    }
    std::size_t feasibleParentCount() const{return feasiblePopulation.size();}
    bool parentsAreFeasible() const {
        return std::all_of(feasibleFitness.begin(),feasibleFitness.end(),[](const Fitness& f){return std::isfinite(f.rank)&&f.rank>=2;});
    }
    void guide(const X& x,Fitness f) {
        if(feasibleOnly){archive(x,f);return;}
        if(pending){guides.push_back({repair(x),f});return;}
        int worst=0;for(int i=1;i<N;++i)if(fitness[worst].better(fitness[i]))worst=i;
        if(f.better(fitness[worst])){population[worst]=repair(x);fitness[worst]=f;}
    }
    X ask(int strategy) {
        mode=strategy;target=cursor%N;pending=true;
        // The proposal stream is keyed by the measured-candidate cursor, so
        // an asynchronous snapshot cannot replay the previous batch.
        drawSerial=1ULL+1000003ULL*static_cast<std::uint64_t>(cursor);
        if(feasibleOnly) {
            if(feasiblePopulation.empty())throw std::logic_error("Algorithm optimization requires measured feasible seeds");
            const auto choose=[&](){return int(uniform()*feasiblePopulation.size())%int(feasiblePopulation.size());};
            const auto compete=[&](){int a=choose();for(int j=0;j<2;++j){const int b=choose();if(feasibleFitness[b].better(feasibleFitness[a]))a=b;}return a;};
            if(mode==1) {
                const int a=compete(),b=compete();const double t=uniform();candidate=t*feasiblePopulation[a]+(1-t)*feasiblePopulation[b];
                if(uniform()<.25)for(int j=0;j<D;++j)candidate[j]+=.3*normalValue();
            } else if(mode==2 && feasiblePopulation.size()>=4) {
                const int parent=choose();int a,b,c;do{a=choose();}while(a==parent);
                do{b=choose();}while(b==parent||b==a);do{c=choose();}while(c==parent||c==a||c==b);
                const X donor=feasiblePopulation[a]+.7*(feasiblePopulation[b]-feasiblePopulation[c]);
                candidate=feasiblePopulation[parent];const int forced=int(uniform()*D)%D;
                for(int j=0;j<D;++j)if(j==forced||uniform()<.9)candidate[j]=donor[j];
            } else if(mode==3) {
                Eigen::SelfAdjointEigenSolver<Matrix> eig(C);X z;for(int j=0;j<D;++j)z[j]=normalValue();
                candidate=mean+sigma*eig.eigenvectors()*eig.eigenvalues().cwiseMax(1e-12).cwiseSqrt().asDiagonal()*z;
            } else {
                // With fewer than four feasible DE donors, perturb a verified
                // parent instead of borrowing an infeasible placeholder.
                candidate=feasiblePopulation[compete()];for(int j=0;j<D;++j)candidate[j]+=.08*normalValue();
            }
            candidate=repair(candidate,positionBox);return candidate;
        }
        if(cursor<N)candidate=population[target];
        else if(mode==1) { // Elitist real-coded GA, tournament selection.
            int a=tournament(),b=tournament();double t=uniform();
            candidate=t*population[a]+(1-t)*population[b];
            if(uniform()<.25)for(int j=0;j<D;++j)candidate[j]+=.3*normalValue();
        } else if(mode==2) { // DE/rand/1/bin; distinct donors and forced crossover.
            int a,b,c;do{a=index();}while(a==target);
            do{b=index();}while(b==target||b==a);
            do{c=index();}while(c==target||c==a||c==b);
            X donor=population[a]+.7*(population[b]-population[c]);
            candidate=population[target];int forced=index()%D;
            for(int j=0;j<D;++j)if(j==forced||uniform()<.9)candidate[j]=donor[j];
        } else { // Full covariance CMA-ES sampling.
            Eigen::SelfAdjointEigenSolver<Matrix> eig(C);
            Matrix B=eig.eigenvectors();
            X z;for(int j=0;j<D;++j)z[j]=normalValue();
            candidate=mean+sigma*B*eig.eigenvalues().cwiseMax(1e-12).cwiseSqrt().asDiagonal()*z;
        }
        candidate=repair(candidate);return candidate;
    }
    // Generate one complete proposal generation from a value snapshot. No
    // synthetic fitness is fed back; only the caller's real measurements commit.
    std::pair<std::vector<X>,std::uint64_t> proposalBatch(int strategy) const {
        auto snapshot=*this;std::vector<X> out;out.reserve(N);
        for(int i=0;i<N;++i){out.push_back(snapshot.ask(strategy));++snapshot.cursor;}
        return {std::move(out),snapshot.drawSerial};
    }
    void adoptSampler(std::uint64_t state){drawSerial=state;}
    void measuredCandidate(const X& value,int strategy) {
        candidate=repair(value,positionBox);mode=strategy;target=cursor%N;pending=true;
    }
    void tell(Fitness f) {
        offspring.push_back(candidate);scores.push_back(f);++cursor;
        if(offspring.size()!=static_cast<std::size_t>(N))return;
        if(feasibleOnly) {
            // No rejected state updates parents or the CMA distribution.
            if(mode==3)adaptFeasible();
            for(std::size_t i=0;i<offspring.size();++i)archive(offspring[i],scores[i]);
            offspring.clear();scores.clear();pending=false;++committedGenerations;return;
        }
        if(mode==3 && cursor>N)adapt();
        else {
            if(mode==1 && cursor>N) {
                auto all=population;auto ranks=fitness;
                all.insert(all.end(),offspring.begin(),offspring.end());
                ranks.insert(ranks.end(),scores.begin(),scores.end());
                std::vector<int> order(2*N);for(int i=0;i<2*N;++i)order[i]=i;
                std::stable_sort(order.begin(),order.end(),[&](int a,int b){return ranks[a].better(ranks[b]);});
                for(int i=0;i<N;++i){population[i]=all[order[i]];fitness[i]=ranks[order[i]];}
            } else for(int i=0;i<N;++i)if(cursor==N || scores[i].better(fitness[i])) {
                population[i]=offspring[i];fitness[i]=scores[i];
            }
            offspring.clear();scores.clear();
            int best=0;for(int i=1;i<N;++i)if(fitness[i].better(fitness[best]))best=i;
            mean=population[best];
        }
        pending=false;auto saved=std::move(guides);guides.clear();
        for(const auto& g:saved)guide(g.first,g.second);
        ++committedGenerations;
    }
    int completedGenerations() const {return committedGenerations;}

private:
    const bool feasibleOnly,positionBox;
    std::vector<X> feasiblePopulation;
    std::vector<Fitness> feasibleFitness;
    using Key=std::array<long long,D>;
    std::set<Key> feasibleKeys;
    static Key key(const X& x){Key k;for(int i=0;i<D;++i)k[i]=std::llround(x[i]*1e10);return k;}
    void archive(const X& value,Fitness f) {
        if(!value.allFinite() || !std::isfinite(f.rank) || f.rank<2)return;
        // Do not repair a measured state into a different, untested parent.
        if((repair(value,positionBox)-value).norm()>1e-9)return;
        const auto k=key(value);if(feasibleKeys.count(k))return;
        if(feasiblePopulation.empty())mean=value;
        if(feasiblePopulation.size()<static_cast<std::size_t>(N)) {
            feasiblePopulation.push_back(value);feasibleFitness.push_back(f);feasibleKeys.insert(k);return;
        }
        int worst=0;for(int i=1;i<N;++i)if(feasibleFitness[worst].better(feasibleFitness[i]))worst=i;
        if(f.better(feasibleFitness[worst])) {
            feasibleKeys.erase(key(feasiblePopulation[worst]));feasibleKeys.insert(k);
            feasiblePopulation[worst]=value;feasibleFitness[worst]=f;
        }
    }
    void adaptFeasible() {
        std::vector<int> order;for(int i=0;i<int(scores.size());++i)if(std::isfinite(scores[i].rank)&&scores[i].rank>=2)order.push_back(i);
        if(order.empty())return;
        std::stable_sort(order.begin(),order.end(),[&](int a,int b){return scores[a].better(scores[b]);});
        const int count=std::min(mu,int(order.size()));double sum=0,sq=0;std::vector<double> w(count);
        for(int i=0;i<count;++i){w[i]=std::log(count+.5)-std::log(i+1.);sum+=w[i];}
        X next=X::Zero();for(int i=0;i<count;++i){w[i]/=sum;sq+=w[i]*w[i];next+=w[i]*offspring[order[i]];}
        const double eff=1/sq,cs=(eff+2)/(D+eff+5),cc=(4+eff/D)/(D+4+2*eff/D);
        const double c1=2/(std::pow(D+1.3,2)+eff),cm=std::min(1-c1,2*(eff-2+1/eff)/(std::pow(D+2.,2)+eff));
        Eigen::SelfAdjointEigenSolver<Matrix> eig(C);const Matrix B=eig.eigenvectors();
        const Matrix inv=B*eig.eigenvalues().cwiseMax(1e-12).cwiseSqrt().cwiseInverse().asDiagonal()*B.transpose();
        const X y=(next-mean)/sigma;ps=(1-cs)*ps+std::sqrt(cs*(2-cs)*eff)*inv*y;
        const double chi=std::sqrt(double(D))*(1-1./(4*D)+1./(21*D*D));
        const bool h=ps.norm()/std::sqrt(1-std::pow(1-cs,2*(generation+1)))<(1.4+2./(D+1))*chi;
        pc=(1-cc)*pc+(h?1:0)*std::sqrt(cc*(2-cc)*eff)*y;
        Matrix rankMu=Matrix::Zero();for(int i=0;i<count;++i){const X d=(offspring[order[i]]-mean)/sigma;rankMu+=w[i]*d*d.transpose();}
        C=(1-c1-cm+(h?0:c1*cc*(2-cc)))*C+c1*pc*pc.transpose()+cm*rankMu;
        C=(.5*(C+C.transpose())).eval();C.diagonal().array()+=1e-12;
        sigma=std::clamp(sigma*std::exp(cs/(1+2*std::max(0.,std::sqrt((eff-1)/(D+1))-1)+cs)*(ps.norm()/chi-1)),.01,1.0);
        mean=next;++generation;
    }
    const int N,mu;
    int committedGenerations=0;
    bool pending=false;std::vector<std::pair<X,Fitness>> guides;
    std::vector<X> population,offspring;std::vector<Fitness> fitness,scores;
    X mean,candidate,pc=X::Zero(),ps=X::Zero();
    Matrix C=Matrix::Identity();
    double sigma=.35;int cursor=0,target=0,mode=1,generation=0;
    std::uint64_t drawSerial=0;
    static double radicalInverse(std::uint64_t value,unsigned base) {
        double result=0.,scale=1.;
        while(value){scale/=static_cast<double>(base);result+=scale*static_cast<double>(value%base);value/=base;}
        return result;
    }
    double uniform(){
        // Branching/tournament draws need independent dimensions. Consecutive
        // base-2 Halton values are correlated and can lock GA into one parent.
        // Keep geometric coverage Halton-based; scramble only scalar choices.
        auto bits=(++drawSerial)+0x9e3779b97f4a7c15ULL;
        bits=(bits^(bits>>30))*0xbf58476d1ce4e5b9ULL;
        bits=(bits^(bits>>27))*0x94d049bb133111ebULL;
        bits^=bits>>31;
        return double(bits>>11)*0x1.0p-53;
    }
    double normalValue(){
        const auto n=++drawSerial;
        const double u=std::max(1e-12,radicalInverse(n,2));
        const double v=radicalInverse(n,3);
        return std::sqrt(-2.*std::log(u))*std::cos(2.*std::acos(-1.)*v);
    }
    int index(){return std::min(N-1,int(uniform()*N));}
    int tournament(){int a=index();for(int i=0;i<2;++i){int b=index();if(fitness[b].better(fitness[a]))a=b;}return a;}
    void adapt() {
        std::vector<int> order(N);for(int i=0;i<N;++i)order[i]=i;
        std::stable_sort(order.begin(),order.end(),[&](int a,int b){return scores[a].better(scores[b]);});
        double sum=0,sq=0;std::vector<double> w(mu);
        for(int i=0;i<mu;++i){w[i]=std::log(mu+.5)-std::log(i+1.);sum+=w[i];}
        X next=X::Zero();for(int i=0;i<mu;++i){w[i]/=sum;sq+=w[i]*w[i];next+=w[i]*offspring[order[i]];}
        double eff=1/sq,cs=(eff+2)/(D+eff+5),cc=(4+eff/D)/(D+4+2*eff/D);
        double c1=2/(std::pow(D+1.3,2)+eff),cm=std::min(1-c1,2*(eff-2+1/eff)/(std::pow(D+2.,2)+eff));
        Eigen::SelfAdjointEigenSolver<Matrix> eig(C);
        auto B=eig.eigenvectors().eval();
        Matrix inv=B*eig.eigenvalues().cwiseMax(1e-12).cwiseSqrt().cwiseInverse().asDiagonal()*B.transpose();
        X y=(next-mean)/sigma;
        ps=(1-cs)*ps+std::sqrt(cs*(2-cs)*eff)*inv*y;
        double chi=std::sqrt(double(D))*(1-1./(4*D)+1./(21*D*D));
        bool h=ps.norm()/std::sqrt(1-std::pow(1-cs,2*(generation+1)))<(1.4+2./(D+1))*chi;
        pc=(1-cc)*pc+(h?1:0)*std::sqrt(cc*(2-cc)*eff)*y;
        Matrix rankMu=Matrix::Zero();
        for(int i=0;i<mu;++i){X d=(offspring[order[i]]-mean)/sigma;rankMu+=w[i]*d*d.transpose();}
        C=(1-c1-cm+(h?0:c1*cc*(2-cc)))*C+c1*pc*pc.transpose()+cm*rankMu;
        C=(.5*(C+C.transpose())).eval();C.diagonal().array()+=1e-12;
        sigma=std::clamp(sigma*std::exp(cs/(1+2*std::max(0.,std::sqrt((eff-1)/(D+1))-1)+cs)*(ps.norm()/chi-1)),.01,1.0);
        mean=repair(next);++generation;offspring.clear();scores.clear();
    }
};
using PointSearchPopulation=BasicPointSearchPopulation<4>;
using TransitionSearchPopulation=BasicPointSearchPopulation<7>;
}
