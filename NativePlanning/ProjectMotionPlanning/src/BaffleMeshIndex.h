#pragma once
#include <Eigen/Geometry>
#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <numeric>
#include <vector>

namespace rws_native_planning {
// Immutable local-space BVH. Narrow-phase predicates remain in baffle space.
class BaffleMeshIndex {
public:
    using V3=Eigen::Vector3d;
    using Triangle=std::array<V3,3>;
    explicit BaffleMeshIndex(const std::vector<Triangle>& triangles) {
        order_.resize(triangles.size());std::iota(order_.begin(),order_.end(),0);
        nodes_.reserve(triangles.size()*2);
        if(!triangles.empty())build(triangles,0,order_.size());
    }
    std::pair<V3,V3> bounds(const std::vector<Triangle>& triangles,const Eigen::Isometry3d& tf) const {
        V3 lo,hi;
        for(int axis=0;axis<3;++axis){hi[axis]=support(triangles,tf,axis,1);lo[axis]=-support(triangles,tf,axis,-1);}
        return {lo,hi};
    }
    bool contains(const std::vector<Triangle>& triangles,const Eigen::Isometry3d& tf,const V3& p) const {
        if(nodes_.empty())return false;
        const V3 ray=V3(1,0.3713906763541037,0.6947465906068658).normalized();
        const V3 origin=tf.inverse()*p,direction=tf.linear().transpose()*ray;
        std::vector<double> hits;hits.reserve(16);
        const auto visit=[&](auto&& self,int id)->void{
            const auto& node=nodes_[id];if(!rayBox(node,origin,direction))return;
            if(node.left>=0){self(self,node.left);self(self,node.right);return;}
            for(size_t j=node.begin;j<node.end;++j){const auto& local=triangles[order_[j]];
                const V3 a=tf*local[0],b=tf*local[1],c=tf*local[2];
                const V3 e=b-a,f=c-a,h=ray.cross(f);double det=e.dot(h);if(std::abs(det)<1e-12)continue;
                const V3 s=p-a;double u=s.dot(h)/det;if(u<0||u>1)continue;
                const V3 q=s.cross(e);double v=ray.dot(q)/det;if(v<0||u+v>1)continue;
                double d=f.dot(q)/det;if(d>1e-9)hits.push_back(d);
            }
        };
        visit(visit,0);std::sort(hits.begin(),hits.end());
        hits.erase(std::unique(hits.begin(),hits.end(),[](double a,double b){return std::abs(a-b)<1e-8;}),hits.end());
        return hits.size()%2!=0;
    }
    template<class Visitor> bool slab(const std::vector<Triangle>& triangles,const Eigen::Isometry3d& tf,
        const V3& normal,const V3& center,double half,Visitor&& visitor) const {
        if(nodes_.empty())return false;
        const V3 n=tf.linear().transpose()*normal;const double offset=normal.dot(tf.translation()-center);
        const auto visit=[&](auto&& self,int id)->bool{
            const auto& node=nodes_[id];const V3 mid=(node.lo+node.hi)*.5,rad=(node.hi-node.lo)*.5;
            const double z=n.dot(mid)+offset,r=n.cwiseAbs().dot(rad),padding=1e-8+1e-9*(1+std::abs(z)+r);
            if(z-r>half+padding || z+r<-half-padding)return false;
            if(node.left>=0)return self(self,node.left)||self(self,node.right);
            for(size_t j=node.begin;j<node.end;++j)if(visitor(triangles[order_[j]]))return true;
            return false;
        };
        return visit(visit,0);
    }
private:
    struct Node{V3 lo=V3::Constant(std::numeric_limits<double>::infinity()),hi=-lo;size_t begin=0,end=0;int left=-1,right=-1;};
    std::vector<Node> nodes_;std::vector<size_t> order_;
    int build(const std::vector<Triangle>& triangles,size_t begin,size_t end){
        Node n;n.begin=begin;n.end=end;
        for(size_t i=begin;i<end;++i)for(const auto& p:triangles[order_[i]]){n.lo=n.lo.cwiseMin(p);n.hi=n.hi.cwiseMax(p);}
        const int id=static_cast<int>(nodes_.size());nodes_.push_back(n);
        if(end-begin>8){Eigen::Index axis;(n.hi-n.lo).maxCoeff(&axis);const size_t mid=begin+(end-begin)/2;
            std::nth_element(order_.begin()+begin,order_.begin()+mid,order_.begin()+end,[&](size_t a,size_t b){
                return triangles[a][0][axis]+triangles[a][1][axis]+triangles[a][2][axis] < triangles[b][0][axis]+triangles[b][1][axis]+triangles[b][2][axis];});
            nodes_[id].left=build(triangles,begin,mid);nodes_[id].right=build(triangles,mid,end);
        }return id;
    }
    static double bound(const Node& n,const Eigen::Isometry3d& tf,int axis,double sign){
        const V3 d=sign*tf.linear().row(axis).transpose();const V3 mid=(n.lo+n.hi)*.5,rad=(n.hi-n.lo)*.5;
        return d.dot(mid)+d.cwiseAbs().dot(rad)+sign*tf.translation()[axis];
    }
    double support(const std::vector<Triangle>& triangles,const Eigen::Isometry3d& tf,int axis,double sign)const{
        double best=-std::numeric_limits<double>::infinity();
        const auto visit=[&](auto&& self,int id)->void{
            const auto& n=nodes_[id];const double upper=bound(n,tf,axis,sign);
            if(upper+1e-9*(1+std::abs(upper))<best)return;
            if(n.left>=0){const bool leftFirst=bound(nodes_[n.left],tf,axis,sign)>=bound(nodes_[n.right],tf,axis,sign);
                self(self,leftFirst?n.left:n.right);self(self,leftFirst?n.right:n.left);return;}
            for(size_t i=n.begin;i<n.end;++i)for(const auto& p:triangles[order_[i]])best=std::max(best,sign*(tf*p)[axis]);
        };
        if(!nodes_.empty())visit(visit,0);return best;
    }
    static bool rayBox(const Node& n,const V3& p,const V3& d){
        double first=0,last=std::numeric_limits<double>::infinity();
        for(int axis=0;axis<3;++axis){const double pad=1e-9*(1+std::max({std::abs(n.lo[axis]),std::abs(n.hi[axis]),std::abs(p[axis])}));
            if(d[axis]==0){if(p[axis]<n.lo[axis]-pad||p[axis]>n.hi[axis]+pad)return false;continue;}
            double a=(n.lo[axis]-pad-p[axis])/d[axis],b=(n.hi[axis]+pad-p[axis])/d[axis];if(a>b)std::swap(a,b);
            first=std::max(first,a);last=std::min(last,b);if(first>last)return false;
        }return true;
    }
};
}
