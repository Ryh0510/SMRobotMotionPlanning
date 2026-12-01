#pragma once
#include <Eigen/Geometry>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <stdexcept>
#include <vector>

namespace rws_native_planning {
// Isolated experiment: source-local XYZ Euler offsets and one radial spray
// distance. TCP translation is derived from the fixed spray target by caller.
class CollisionGeneticPopulation {
public:
    using X=Eigen::Matrix<double,7,1>;
    struct Parent {X x;double cost;};
    explicit CollisionGeneticPopulation(unsigned seed,bool transition=false,bool box=false):transition(transition),box(box){(void)seed;}
    static X repair(X x,bool transition=false,bool box=false) {
        for(int j=0;j<4;++j)x[j]=std::clamp(x[j],-1.,1.);
        if(transition) {
            if(x.head<3>().norm()>1.)x.head<3>().normalize();
            if(box)for(int j=4;j<7;++j)x[j]=std::clamp(x[j],-1.,1.);
            else if(x.tail<3>().norm()>1.)x.tail<3>().normalize();
        } else x.tail<3>().setZero();
        return x;
    }
    static Eigen::Quaterniond rotation(const Eigen::Quaterniond& reference,const X& x,double limit) {
        return (reference*Eigen::Quaterniond(Eigen::AngleAxisd(limit*x[0],Eigen::Vector3d::UnitX())*
            Eigen::AngleAxisd(limit*x[1],Eigen::Vector3d::UnitY())*
            Eigen::AngleAxisd(limit*x[2],Eigen::Vector3d::UnitZ()))).normalized();
    }
    static std::vector<X> exploration(int count,unsigned seed,unsigned ordinal,bool transition=false,bool box=false) {
        (void)seed;
        const auto radicalInverse=[](std::uint64_t value,unsigned base) {
            double result=0.0,scale=1.0;
            while(value!=0) { scale/=static_cast<double>(base); result+=scale*static_cast<double>(value%base); value/=base; }
            return result;
        };
        std::vector<X> out;out.reserve(count);
        // Deterministic product coverage: every batch is split into fixed
        // distance strata and a balanced 3-D attitude grid. No random draw is
        // used, so every attitude cell is paired with every distance stratum
        // and the same request produces the same batch.
        constexpr int distanceStrata=16;
        const int attitudeCount=std::max(1,(count+distanceStrata-1)/distanceStrata);
        const auto grid=balancedGrid(attitudeCount);
        for(int i=0;i<count;++i) {
            const std::uint64_t n=1ULL+static_cast<std::uint64_t>(ordinal)*static_cast<std::uint64_t>(count)+static_cast<std::uint64_t>(i);
            X x=X::Zero();
            const int attitude=std::min(attitudeCount-1,i/distanceStrata);
            const int ix=attitude%grid[0];
            const int iy=(attitude/grid[0])%grid[1];
            const int iz=attitude/(grid[0]*grid[1]);
            // Jitter only inside each cell. The cell identity gives exact
            // product stratification; the ordinal-dependent low-discrepancy
            // offset prevents later batches from repeating the first batch.
            x[0]=-1.0+2.0*(static_cast<double>(ix)+radicalInverse(n,2))/grid[0];
            x[1]=-1.0+2.0*(static_cast<double>(iy)+radicalInverse(n,3))/grid[1];
            x[2]=-1.0+2.0*(static_cast<double>(iz)+radicalInverse(n,5))/grid[2];
            const int stratum=i%distanceStrata;
            x[3]=-1.0+2.0*(static_cast<double>(stratum)+radicalInverse(n,17))/distanceStrata;
            if(transition) {
                // Independent local XYZ translation, also generated from
                // fixed low-discrepancy coordinates so the pose grid remains
                // a product with the distance grid.
                x[4]=2.0*radicalInverse(n,7)-1.0;
                x[5]=2.0*radicalInverse(n,11)-1.0;
                x[6]=2.0*radicalInverse(n,13)-1.0;
                if(!box) {
                    const double norm=x.tail<3>().norm();
                    if(norm>1e-12)x.tail<3>()*=std::cbrt(radicalInverse(n,17))/norm;
                }
                // Rotation-vector norm preserves the transition angular cap.
                if(x.head<3>().norm()>1.)x.head<3>().normalize();
            }
            out.push_back(repair(x,transition,box));
        }
        return out;
    }
    void accepted(const X& x,double cost) {
        if(!x.allFinite() || !std::isfinite(cost) || (repair(x,transition,box)-x).norm()>1e-9)return;
        for(auto& p:parents)if((p.x-x).cwiseAbs().maxCoeff()<.035) {
            if(cost<p.cost)p={x,cost};return;
        }
        if(parents.size()<256){parents.push_back({x,cost});return;}
        auto best=std::min_element(parents.begin(),parents.end(),less);
        auto worst=std::max_element(parents.begin(),parents.end(),less);
        if(cost<worst->cost){*worst={x,cost};return;}
        // Reserve occasional slots for measured, distinct feasible regions.
        if(++overflow%8==0) {
            auto slot=parents.begin()+(overflow/8)%parents.size();
            if(slot==best)slot=parents.begin()+((slot-parents.begin()+1)%parents.size());
            *slot={x,cost};
        }
    }
    std::vector<X> offspring(int count,int generation) {
        if(parents.empty())throw std::logic_error("No measured feasible genetic parents");
        const auto radical=[](std::uint64_t value,unsigned base) {
            double result=0.,scale=1.;
            while(value){scale/=static_cast<double>(base);result+=scale*static_cast<double>(value%base);value/=base;}
            return result;
        };
        std::vector<X> out;out.reserve(count);
        for(int i=0;i<count;++i) {
            const std::uint64_t n=1ULL+static_cast<std::uint64_t>(generation)*static_cast<std::uint64_t>(count)+static_cast<std::uint64_t>(i);
            const std::size_t aIndex=static_cast<std::size_t>(radical(n,19)*parents.size())%parents.size();
            const std::size_t bIndex=static_cast<std::size_t>(radical(n,23)*parents.size())%parents.size();
            const auto& a=parents[aIndex].x;const auto& b=parents[bIndex].x;
            X child=X::Zero();
            for(int j=0;j<(transition?7:4);++j) {
                const double alpha=radical(n,29u+static_cast<unsigned>(j));
                child[j]=alpha*a[j]+(1-alpha)*b[j];
                const double mutation=(i%4==0?.15:.035)/std::sqrt(1.+generation);
                child[j]+=(2.*radical(n,37u+static_cast<unsigned>(j))-1.)*mutation;
            }
            if(i%8==0)child*=.25+.75*radical(n,47);
            out.push_back(repair(child,transition,box));
        }
        return out;
    }
    std::size_t size()const{return parents.size();}
    const std::vector<Parent>& entries()const{return parents;}
private:
    static std::array<int,3> balancedGrid(int count) {
        int bestA=1,bestB=1,bestC=count;
        int bestSpread=count-1;
        for(int a=1;a<=count;++a) {
            if(count%a!=0)continue;
            const int remainder=count/a;
            for(int b=a;b<=remainder;++b) {
                if(remainder%b!=0)continue;
                const int c=remainder/b;
                const int spread=c-a;
                if(spread<bestSpread) {bestA=a;bestB=b;bestC=c;bestSpread=spread;}
            }
        }
        return {bestA,bestB,bestC};
    }
    static bool less(const Parent& a,const Parent& b){return a.cost<b.cost;}
    std::vector<Parent> parents;
    unsigned overflow=0;
    bool transition=false,box=false;
};
}
