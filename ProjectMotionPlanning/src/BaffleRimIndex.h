#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <numeric>
#include <vector>
#include <Eigen/Geometry>

namespace motion_planning { namespace detail {
// Exact rim queries. Search distances remain merit only. Polygon intersection
// uses the original VirtualBaffle predicates, with an edge AABB index only.
class BaffleRimIndex {
public:
    using Point=std::array<double,2>;
    using Rings=std::vector<std::vector<Point>>;
    explicit BaffleRimIndex(const Rings& rings) {
        for(const auto& ring:rings)for(std::size_t j=0;j<ring.size();++j)
            segments.push_back({ring[j],ring[(j+1)%ring.size()],ring.size()>=3});
        order.resize(segments.size());std::iota(order.begin(),order.end(),0);
        nodes.reserve(2*segments.size());
        if(!segments.empty())build(0,int(segments.size()));
    }
    bool contains(const Point& p) const {
        return finite(p) && !nodes.empty() && parity(0,p);
    }
    double distance(const Point& p) const {
        if(!finite(p) || nodes.empty())return std::numeric_limits<double>::infinity();
        double best=std::numeric_limits<double>::infinity();nearest(0,p,best);return std::sqrt(best);
    }
    bool intersectsPolygon(const std::vector<Eigen::Vector2d>& polygon,double clearance) const {
        for(const auto& p:polygon)if(!contains({p.x(),p.y()}))return true;
        if(polygon.empty() || nodes.empty())return false;
        Point lo{polygon[0].x(),polygon[0].y()},hi=lo;
        for(const auto& p:polygon)for(int j=0;j<2;++j){lo[j]=std::min(lo[j],p[j]);hi[j]=std::max(hi[j],p[j]);}
        return polygonIntersects(0,polygon,lo,hi,clearance);
    }
private:
    struct Segment {Point a,b;bool parity;};
    struct Node {Point lo,hi;int begin=0,end=0,left=-1,right=-1;};
    std::vector<Segment> segments;
    std::vector<int> order;
    std::vector<Node> nodes;
    static double originalDistance(const Eigen::Vector2d& p,const Eigen::Vector2d& a,const Eigen::Vector2d& b) {
        const Eigen::Vector2d edge=b-a;
        if(edge.squaredNorm()<1e-18)return (p-a).norm();
        return (p-a-std::clamp((p-a).dot(edge)/edge.squaredNorm(),0.,1.)*edge).norm();
    }
    static double cross(const Eigen::Vector2d& a,const Eigen::Vector2d& b){return a.x()*b.y()-a.y()*b.x();}
    static bool originalSegments(const Eigen::Vector2d& a,const Eigen::Vector2d& b,
        const Eigen::Vector2d& c,const Eigen::Vector2d& d,double margin) {
        const double u=cross(b-a,c-a),v=cross(b-a,d-a),w=cross(d-c,a-c),z=cross(d-c,b-c);
        if(((u>1e-9 && v<-1e-9)||(u<-1e-9 && v>1e-9)) &&
           ((w>1e-9 && z<-1e-9)||(w<-1e-9 && z>1e-9)))return true;
        return std::min({originalDistance(a,c,d),originalDistance(b,c,d),
            originalDistance(c,a,b),originalDistance(d,a,b)})<=margin+1e-9;
    }
    bool polygonIntersects(int id,const std::vector<Eigen::Vector2d>& polygon,
        const Point& lo,const Point& hi,double clearance) const {
        const auto& node=nodes[id];
        // Extra broad-phase reserve affects work only; leaf tolerances are unchanged.
        for(int j=0;j<2;++j)if(node.lo[j]>hi[j]+clearance+1e-8 || node.hi[j]<lo[j]-clearance-1e-8)return false;
        if(node.left>=0)return polygonIntersects(node.left,polygon,lo,hi,clearance) || polygonIntersects(node.right,polygon,lo,hi,clearance);
        for(int k=node.begin;k<node.end;++k) {
            const auto& segment=segments[order[k]];
            const Eigen::Vector2d a(segment.a[0],segment.a[1]),b(segment.b[0],segment.b[1]);
            for(std::size_t j=0;j<polygon.size();++j)if(originalSegments(a,b,polygon[j],polygon[(j+1)%polygon.size()],clearance))return true;
            if(polygon.size()>=3) {
                bool hit=false;
                for(std::size_t i=0,j=polygon.size()-1;i<polygon.size();j=i++) {
                    const auto& c=polygon[i];const auto& d=polygon[j];
                    if((c.y()>a.y())!=(d.y()>a.y()) && a.x()<(d.x()-c.x())*(a.y()-c.y())/(d.y()-c.y())+c.x())hit=!hit;
                }
                if(hit)return true;
            }
        }
        return false;
    }
    static bool finite(const Point& p){return std::isfinite(p[0]) && std::isfinite(p[1]);}
    int build(int begin,int end) {
        Node n;n.begin=begin;n.end=end;
        n.lo={std::numeric_limits<double>::infinity(),std::numeric_limits<double>::infinity()};
        n.hi={-n.lo[0],-n.lo[1]};
        for(int k=begin;k<end;++k){const auto& s=segments[order[k]];for(int j=0;j<2;++j){n.lo[j]=std::min({n.lo[j],s.a[j],s.b[j]});n.hi[j]=std::max({n.hi[j],s.a[j],s.b[j]});}}
        const int id=int(nodes.size());nodes.push_back(n);
        if(end-begin>8){const int axis=n.hi[0]-n.lo[0]>=n.hi[1]-n.lo[1]?0:1,mid=(begin+end)/2;
            std::nth_element(order.begin()+begin,order.begin()+mid,order.begin()+end,[&](int a,int b){
                const double x=segments[a].a[axis]+segments[a].b[axis],y=segments[b].a[axis]+segments[b].b[axis];return x==y?a<b:x<y;});
            n.left=build(begin,mid);n.right=build(mid,end);nodes[id]=n;}
        return id;
    }
    static double lowerBound(const Node& n,const Point& p){double v=0;for(int j=0;j<2;++j){const double d=std::max({n.lo[j]-p[j],0.,p[j]-n.hi[j]});v+=d*d;}return v;}
    static double segmentDistance(const Segment& s,const Point& p){
        const double x=s.b[0]-s.a[0],y=s.b[1]-s.a[1],rx=p[0]-s.a[0],ry=p[1]-s.a[1],length=x*x+y*y;
        const double t=length>1e-24?std::clamp((rx*x+ry*y)/length,0.,1.):0.;
        return (rx-t*x)*(rx-t*x)+(ry-t*y)*(ry-t*y);
    }
    void nearest(int id,const Point& p,double& best) const {
        const auto& n=nodes[id];if(lowerBound(n,p)>best+1e-24)return;
        if(n.left<0){for(int k=n.begin;k<n.end;++k)best=std::min(best,segmentDistance(segments[order[k]],p));return;}
        const bool left=lowerBound(nodes[n.left],p)<=lowerBound(nodes[n.right],p);
        nearest(left?n.left:n.right,p,best);nearest(left?n.right:n.left,p,best);
    }
    bool parity(int id,const Point& p) const {
        const auto& n=nodes[id];
        if(n.hi[1]<=p[1] || n.lo[1]>p[1] || n.hi[0]<=p[0])return false;
        if(n.left>=0)return parity(n.left,p)!=parity(n.right,p);
        bool hit=false;
        for(int k=n.begin;k<n.end;++k){const auto& s=segments[order[k]];
            // Same edge orientation/arithmetic as VirtualBaffle::apertureContains.
            const auto& a=s.b;const auto& b=s.a;
            if(s.parity && (a[1]>p[1])!=(b[1]>p[1]) && p[0]<(b[0]-a[0])*(p[1]-a[1])/(b[1]-a[1])+a[0])hit=!hit;}
        return hit;
    }
};
}}
