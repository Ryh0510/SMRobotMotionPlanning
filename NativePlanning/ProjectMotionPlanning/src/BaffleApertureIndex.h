#pragma once
#include <NativePlanning/BaffleGeometry.h>
#include <algorithm>
#include <numeric>

namespace rws_native_planning {
// Spatial index for the exact existing even/odd aperture and contact predicates.
class BaffleApertureIndex {
    using V2=Eigen::Vector2d;
    using V3=Eigen::Vector3d;
    using Triangle=rws_native_baffle::VirtualBaffle::Triangle;
    static constexpr double eps=1e-8;
    struct Segment {V2 a,b,lo,hi;};
    struct Node {V2 lo=V2::Constant(1e300),hi=V2::Constant(-1e300);size_t begin=0,end=0;int left=-1,right=-1;};
    std::vector<Segment> segments_;std::vector<size_t> order_;std::vector<Node> nodes_;
public:
    explicit BaffleApertureIndex(const rws_native_baffle::VirtualBaffle& g){
        for(const auto& ring:g.contours)for(size_t i=0;i<ring.size();++i){const V2 a=ring[i],b=ring[(i+1)%ring.size()];segments_.push_back({a,b,a.cwiseMin(b),a.cwiseMax(b)});}
        order_.resize(segments_.size());std::iota(order_.begin(),order_.end(),0);nodes_.reserve(order_.size()*2);
        if(!order_.empty())build(0,order_.size());
    }
    bool apertureContains(const V2& p)const{
        bool inside=false,boundary=false;
        query(V2(p.x()-eps,p.y()-eps),V2(1e300,p.y()+eps),[&](const Segment& s){const V2 e=s.b-s.a;
            if(std::abs(cross(e,p-s.a))<eps*std::max(eps,e.norm())&&(p-s.a).dot(p-s.b)<=eps*eps){boundary=true;return true;}
            if((s.a.y()>p.y())!=(s.b.y()>p.y())&&p.x()<(s.b.x()-s.a.x())*(p.y()-s.a.y())/(s.b.y()-s.a.y())+s.a.x())inside=!inside;
            return false;
        });return inside&&!boundary;
    }
    bool intersectsTriangle(const rws_native_baffle::VirtualBaffle& g,const Triangle& t,double clearance)const{
        if(!g.enabled)return false;
        const double h=g.thickness/2+clearance;std::vector<V3> poly(t.begin(),t.end());
        for(int sign:{-1,1}){std::vector<V3> next;for(size_t i=0;i<poly.size();++i){const auto& a=poly[i];const auto& b=poly[(i+1)%poly.size()];double da=sign*g.normal.dot(a-g.center)-h,db=sign*g.normal.dot(b-g.center)-h;
            if(da<=eps)next.push_back(a);if((da>eps)!=(db>eps))next.push_back(a+(b-a)*(da/(da-db)));}
            poly=std::move(next);if(poly.empty())return false;}
        std::vector<V2> projected;V2 lo=V2::Constant(1e300),hi=V2::Constant(-1e300);
        for(const auto& p:poly){const V2 v(g.axisX.dot(p-g.center),g.axisY.dot(p-g.center));projected.push_back(v);lo=lo.cwiseMin(v);hi=hi.cwiseMax(v);if(!apertureContains(v))return true;}
        const double pad=2*clearance+4*eps;
        const auto contact=[&](const Segment& s){
            if(overlap(projected,{s.a,s.b}))return true;
            if(clearance>0){const V2 n=V2(-(s.b-s.a).y(),(s.b-s.a).x()).normalized()*clearance,along=(s.b-s.a).normalized()*clearance;
                if(overlap(projected,{s.a-along+n,s.b+along+n,s.b+along-n,s.a-along-n}))return true;}
            return false;
        };
        // The legacy SAT intentionally skips axes shorter than eps. Keep its
        // conservative result for degenerate contour edges, even far away.
        for(const auto& s:segments_)if((s.b-s.a).squaredNorm()<eps*eps&&contact(s))return true;
        return query(lo-V2::Constant(pad),hi+V2::Constant(pad),contact);
    }
private:
    static double cross(const V2& a,const V2& b){return a.x()*b.y()-a.y()*b.x();}
    static bool overlap(const std::vector<V2>& a,const std::vector<V2>& b){
        if(a.empty()||b.empty())return false;
        for(const auto* poly:{&a,&b})for(size_t i=0;i<poly->size();++i){const V2 edge=(*poly)[(i+1)%poly->size()]-(*poly)[i];
            for(const V2& axis:{V2(-edge.y(),edge.x()),V2(edge)}){if(axis.norm()<eps)continue;double loA=1e300,hiA=-1e300,loB=1e300,hiB=-1e300;
                for(const auto& p:a){loA=std::min(loA,p.dot(axis));hiA=std::max(hiA,p.dot(axis));}for(const auto& p:b){loB=std::min(loB,p.dot(axis));hiB=std::max(hiB,p.dot(axis));}
                if(hiA<loB-eps*axis.norm()||hiB<loA-eps*axis.norm())return false;}}
        return true;
    }
    int build(size_t begin,size_t end){Node n;n.begin=begin;n.end=end;for(size_t i=begin;i<end;++i){n.lo=n.lo.cwiseMin(segments_[order_[i]].lo);n.hi=n.hi.cwiseMax(segments_[order_[i]].hi);}
        const int id=static_cast<int>(nodes_.size());nodes_.push_back(n);
        if(end-begin>8){Eigen::Index axis;(n.hi-n.lo).maxCoeff(&axis);size_t mid=begin+(end-begin)/2;
            std::nth_element(order_.begin()+begin,order_.begin()+mid,order_.begin()+end,[&](size_t a,size_t b){return segments_[a].lo[axis]+segments_[a].hi[axis]<segments_[b].lo[axis]+segments_[b].hi[axis];});
            nodes_[id].left=build(begin,mid);nodes_[id].right=build(mid,end);}return id;
    }
    template<class F> bool query(const V2& lo,const V2& hi,F&& callback)const{
        const auto visit=[&](auto&& self,int id)->bool{const auto& n=nodes_[id];if((n.lo.array()>hi.array()).any()||(n.hi.array()<lo.array()).any())return false;
            if(n.left>=0)return self(self,n.left)||self(self,n.right);
            for(size_t j=n.begin;j<n.end;++j){const auto& s=segments_[order_[j]];if((s.lo.array()>hi.array()).any()||(s.hi.array()<lo.array()).any())continue;if(callback(s))return true;}return false;};
        return !nodes_.empty()&&visit(visit,0);
    }
};
}
