#pragma once
#include <Eigen/Dense>
#include <vector>
#include <limits>
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <utility>

namespace rws_native_planning {
// RRT exploration of pose parameters, not a collision-certified motion path.
// Only native-accepted endpoint states enter this tree. Parent links are search
// provenance; they confer no acceptance on an untested motion between endpoints.
template<int D> class PointSearchRrt {
public:
    using X=Eigen::Matrix<double,D,1>;
    struct Node { X value; std::size_t parent; double cost; };
    PointSearchRrt(unsigned seed,const X& goal):goal(goal){(void)seed;}
    static constexpr std::size_t maximumNodes=4096;
    void refinementArchive(){nodeLimit=256;}
    void seed(const X& x,double cost) {
        pending=x;pendingParent=nodes.size();accepted(cost);
    }
    X ask() {
        X sample=goal;
        const std::uint64_t n=++sampleSerial;
        if(radicalInverse(n,2)>.35) {
            for(int i=0;i<D;++i)sample[i]=2*radicalInverse(n,2u+static_cast<unsigned>(i))-1;
            const double n=sample.template head<3>().norm();
            if(n>1)sample.template head<3>()/=n;
        }
        pendingParent=0;
        if(nodes.empty()){pending=sample;return pending;}
        double nearest=std::numeric_limits<double>::infinity();
        for(std::size_t i=0;i<nodes.size();++i) {
            const double d=(nodes[i].value-sample).squaredNorm();
            if(d<nearest){nearest=d;pendingParent=i;}
        }
        const X delta=sample-nodes[pendingParent].value;
        pending=nodes[pendingParent].value+delta*std::min(1.,.2/std::max(1e-12,delta.norm()));
        return pending;
    }
    void accepted(double cost) {
        if(!pending.allFinite() || !std::isfinite(cost))return;
        for(const auto& n:nodes)if((n.value-pending).norm()<1e-8)return;
        if(nodes.size()<nodeLimit) {nodes.push_back({pending,pendingParent,cost});return;}
        // Bounded endpoint archive. Keep the best observed feasible state; reserve
        // periodic replacements for exploration so the tree does not collapse.
        const auto best=std::min_element(nodes.begin(),nodes.end(),[](const auto& a,const auto& b){return a.cost<b.cost;});
        const auto bestIndex=static_cast<std::size_t>(best-nodes.begin());
        std::size_t slot=nodes.size();
        if(++overflow%8==0) {
            slot=(overflow/8)%nodes.size();if(slot==bestIndex)slot=(slot+1)%nodes.size();
        } else {
            auto worst=std::max_element(nodes.begin(),nodes.end(),[](const auto& a,const auto& b){return a.cost<b.cost;});
            if(cost>=worst->cost)return;
            slot=static_cast<std::size_t>(worst-nodes.begin());
        }
        // Replacing a search root cannot leave dangling provenance links.
        for(std::size_t i=0;i<nodes.size();++i)if(nodes[i].parent==slot)nodes[i].parent=i;
        nodes[slot]={pending,pendingParent<nodes.size() && pendingParent!=slot?pendingParent:slot,cost};
    }
    std::pair<std::vector<X>,std::uint64_t> proposalBatch(int count) const {
        auto snapshot=*this;std::vector<X> out;out.reserve(count);
        for(int i=0;i<count;++i)out.push_back(snapshot.ask());
        return {std::move(out),snapshot.sampleSerial};
    }
    void adoptSampler(std::uint64_t state){sampleSerial=state;}
    // Small, source-directed trust-region proposals. Every endpoint must still
    // pass the caller's full native IK, state and continuity checks.
    std::pair<std::vector<X>,std::uint64_t> refinementBatch(int count, int round) const {
        std::vector<X> out;out.reserve(count);
        if(nodes.empty())return proposalBatch(count);
        const auto best=std::min_element(nodes.begin(),nodes.end(),[](const auto& a,const auto& b){return a.cost<b.cost;});
        std::vector<const Node*> parents;
        for(const auto& node:nodes)parents.push_back(&node);
        std::partial_sort(parents.begin(),parents.begin()+std::min<std::size_t>(32,parents.size()),parents.end(),[](const auto* a,const auto* b){return a->cost<b->cost;});
        const std::size_t parentCount=std::min<std::size_t>(32,parents.size());
        for(int i=0;i<count;++i) {
            const int slot=i%8;
            const X anchor=(slot>=6 && parentCount>1)?parents[std::size_t(i/8)%parentCount]->value:best->value;
            const X delta=goal-anchor;
            X x=anchor;
            const double t=double(i/8+1)/double((count+7)/8);
            if(slot==0)x=anchor+t*delta;
            else if(slot==1)x.template head<3>()+=t*delta.template head<3>();
            else if(slot==2)x[3]+=t*delta[3];
            else if(slot==3) {
                const int axis=(i/8)%D;
                const double steps[]={.015,.04,.1,.25,.5};
                const double step=steps[(i/(8*D))%5]*(i/(8*D*5)%2?-1.:1.);
                x=anchor+(.15+.7*t)*delta;x[axis]+=step;
            }
            else {
                // Include large improvements as well as boundary polishing;
                // progressively shrink noise, never use unmeasured parents.
                const double toward=std::pow(radicalInverse(static_cast<std::uint64_t>(i)+1,19),3.);
                x=anchor+toward*delta;
                const double radius=(slot==4?.65:slot==5?.25:slot==6?.08:.02)/std::sqrt(1.+round);
                for(int j=0;j<D;++j)x[j]+=radius*(2.*radicalInverse(static_cast<std::uint64_t>(i)+1,23u+static_cast<unsigned>(j))-1.);
            }
            for(int j=0;j<D;++j)x[j]=std::max(-1.,std::min(1.,x[j]));
            const double angle=x.template head<3>().norm();
            if(angle>1)x.template head<3>()/=angle;
            out.push_back(x);
        }
        return {std::move(out),sampleSerial};
    }
    void accepted(const X& value,double cost) {
        pending=value;pendingParent=0;double nearest=std::numeric_limits<double>::infinity();
        for(std::size_t i=0;i<nodes.size();++i){const double d=(nodes[i].value-value).squaredNorm();if(d<nearest){nearest=d;pendingParent=i;}}
        accepted(cost);
    }
    const std::vector<Node>& entries() const{return nodes;}
private:
    static double radicalInverse(std::uint64_t value,unsigned base) {
        double result=0.,scale=1.;
        while(value){scale/=static_cast<double>(base);result+=scale*static_cast<double>(value%base);value/=base;}
        return result;
    }
    X goal,pending=X::Zero();
    std::size_t pendingParent=0,overflow=0,nodeLimit=maximumNodes;
    std::uint64_t sampleSerial=0;
    std::vector<Node> nodes;
};

inline double sourcePoseCost(double angleRad,double distance,double sourceDistance,
                             double translationSquared=0) {
    const double pi=std::acos(-1.);
    const double relative=(distance-sourceDistance)/std::max(1e-6,sourceDistance);
    return std::pow(angleRad/(pi*.5),2)+relative*relative+
        .1*std::max(0.,relative)+translationSquared;
}
}
