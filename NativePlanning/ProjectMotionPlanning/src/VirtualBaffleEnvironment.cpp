#include "BaffleMeshIndex.h"
#include "CollisionWorkerBudget.h"
#include "BaffleApertureIndex.h"
#include <Collision/CollisionGeometryBuilder.h>
#include <Collision/CollisionWorld.h>
#include <NativePlanning/ProjectMotionPlanning/VirtualBaffleEnvironment.h>
#include <AssetCore/AssetManager.h>
#include <SimulationProject/AssetResolver.h>
#include <filesystem>
#include <stdexcept>
#include <mutex>
#include <map>
#include <sstream>
#include <iomanip>
#include <omp.h>
#include <atomic>
namespace rws_native_planning {
namespace {
using Triangle=rws_native_baffle::VirtualBaffle::Triangle;
using V3=Eigen::Vector3d;
std::vector<Triangle> mesh(const std::string& path,const V3& scale){
    auto model=assetcore::AssetManager::instance().loadModel(path,1.f);
    if(!model)throw std::runtime_error("baffle geometry load failed: "+path);
    std::vector<Triangle> out;
    for(const auto& part:model->subMeshes()){
        const auto& g=part.geometry;
        const auto vertex=[&](size_t i)->V3{const auto& v=g.positions.at(i);return V3(v.x(),v.y(),v.z()).cwiseProduct(scale);};
        size_t n=g.indices.empty()?g.positions.size():g.indices.size();
        if(n%3)throw std::runtime_error("baffle geometry is not triangulated: "+path);
        for(size_t i=0;i<n;i+=3)out.push_back({vertex(g.indices.empty()?i:g.indices[i]),vertex(g.indices.empty()?i+1:g.indices[i+1]),vertex(g.indices.empty()?i+2:g.indices[i+2])});
    }
    if(out.empty())throw std::runtime_error("empty baffle collision geometry: "+path);
    return out;
}
std::vector<Triangle> box(const V3& size){
    if(!size.allFinite() || size.minCoeff()<=0)throw std::runtime_error("invalid baffle primitive size");
    std::vector<Triangle> out;V3 p[8];for(int i=0;i<8;++i)p[i]=V3(i&1?1:-1,i&2?1:-1,i&4?1:-1).cwiseProduct(size)/2;
    const int faces[12][3]={{0,1,3},{0,3,2},{4,6,7},{4,7,5},{0,4,5},{0,5,1},{2,3,7},{2,7,6},{0,2,6},{0,6,4},{1,5,7},{1,7,3}};
    for(const auto& f:faces)out.push_back({p[f[0]],p[f[1]],p[f[2]]});return out;
}
constexpr double baffleHalfExtent=VirtualBaffleEnvironment::widthMetres/2;
collision::CollisionObjectPtr collisionMesh(collision::ObjectID id,const std::vector<Triangle>& tris){
    collision::CollisionGeometryBuildRequest request;request.cachePolicy=collision::CollisionGeometryCachePolicy::Bypass;
    request.shape.type=collision::CollisionShapeType::TriangleMesh;
    request.context.label="finite_virtual_baffle";
    for(const auto& t:tris)for(const auto& p:t){request.shape.indices.push_back(static_cast<uint32_t>(request.shape.vertices.size()));request.shape.vertices.push_back(p);}
    auto built=collision::CollisionGeometryBuilder::build(request);
    if(!built.success())throw std::runtime_error("finite baffle collision geometry: "+built.errorMessage);
    return std::make_shared<collision::CollisionObject>(id,built.geometry);
}
// Split at every vertex and every crossing of the finite horizontal edges.
// Within each resulting x interval every contour edge is either wholly in
// the window or wholly outside; clamping the endpoints is then exact.
std::vector<Triangle> finiteFaces(const rws_native_baffle::VirtualBaffle& g){
    std::vector<Triangle> out;if(!g.enabled)return out;
    const double extent=baffleHalfExtent;
    std::vector<double> xs{-extent,extent};
    const auto addX=[&](double x){if(x>-extent&&x<extent)xs.push_back(x);};
    for(const auto& ring:g.contours)for(size_t i=0;i<ring.size();++i){
        const auto& a=ring[i];const auto& b=ring[(i+1)%ring.size()];addX(a.x());
        if(a.y()!=b.y())for(double y:{-extent,extent}){
            const double t=(y-a.y())/(b.y()-a.y());
            if(t>0&&t<1)addX(a.x()+t*(b.x()-a.x()));
        }
    }
    std::sort(xs.begin(),xs.end());xs.erase(std::unique(xs.begin(),xs.end()),xs.end());
    struct Cut{double mid,left,right;};
    for(size_t k=1;k<xs.size();++k){const double l=xs[k-1],r=xs[k],m=l+(r-l)/2;if(!(m>l&&m<r))continue;
        std::vector<Cut> cuts{{-extent,-extent,-extent},{extent,extent,extent}};
        for(const auto& ring:g.contours)for(size_t i=0;i<ring.size();++i){
            const auto& a=ring[i];const auto& b=ring[(i+1)%ring.size()];
            if((a.x()<m)==(b.x()<m))continue;
            const auto y=[&](double x){return a.y()+(b.y()-a.y())*((x-a.x())/(b.x()-a.x()));};
            const double ym=y(m);if(ym>-extent&&ym<extent)cuts.push_back({ym,std::clamp(y(l),-extent,extent),std::clamp(y(r),-extent,extent)});
        }
        std::sort(cuts.begin(),cuts.end(),[](const auto& a,const auto& b){return a.mid<b.mid;});
        for(size_t i=1;i<cuts.size();++i){
            if(g.apertureContains(Eigen::Vector2d(m,(cuts[i-1].mid+cuts[i].mid)/2)))continue;
            const auto point=[&](double x,double y)->V3{return g.center+x*g.axisX+y*g.axisY;};
            const V3 a=point(l,cuts[i-1].left),b=point(r,cuts[i-1].right),c=point(r,cuts[i].right),d=point(l,cuts[i].left);
            out.push_back({a,b,c});out.push_back({a,c,d});
        }
    }
    return out;
}
std::vector<Triangle> solidSurface(const rws_native_baffle::VirtualBaffle& g,std::vector<V3>& witnesses){
    const auto fill=finiteFaces(g);std::vector<Triangle> out;out.reserve(fill.size()*8);
    for(const auto& t:fill){if((t[1]-t[0]).cross(t[2]-t[0]).squaredNorm()<1e-28)continue;
        const V3 half=g.normal*(g.thickness*.5);Triangle a,b;
        for(int i=0;i<3;++i){a[i]=t[i]-half;b[i]=t[i]+half;}
        out.push_back({a[2],a[1],a[0]});out.push_back(b);
        for(int i=0;i<3;++i){int j=(i+1)%3;out.push_back({a[i],a[j],b[j]});out.push_back({a[i],b[j],b[i]});}
        witnesses.push_back((t[0]+t[1]+t[2])/3);
    }
    if(out.empty())throw std::runtime_error("finite baffle contains no solid material");
    return out;
}
bool finiteIntersection(const rws_native_baffle::VirtualBaffle& g,const Triangle& triangle,double margin,const BaffleApertureIndex* index=nullptr){
    // Clip to the finite outer square before applying the unchanged aperture,
    // thickness and conservative L-infinity clearance predicate.
    std::vector<V3> polygon(triangle.begin(),triangle.end());
    for(const auto& axis:{g.axisX,g.axisY})for(int sign:{-1,1}){
        std::vector<V3> next;
        for(size_t i=0;i<polygon.size();++i){const auto& a=polygon[i];const auto& b=polygon[(i+1)%polygon.size()];
            double da=sign*axis.dot(a-g.center)-(baffleHalfExtent+margin),db=sign*axis.dot(b-g.center)-(baffleHalfExtent+margin);
            if(da<=1e-10)next.push_back(a);
            if((da>1e-10)!=(db>1e-10))next.push_back(a+(b-a)*(da/(da-db)));
        }polygon=std::move(next);if(polygon.empty())return false;
    }
    const auto intersects=[&](const Triangle& t){return index?index->intersectsTriangle(g,t,margin):g.intersectsTriangle(t,margin);};
    if(polygon.size()==1)return intersects({polygon[0],polygon[0],polygon[0]});
    if(polygon.size()==2)return intersects({polygon[0],polygon[1],polygon[1]});
    for(size_t i=1;i+1<polygon.size();++i)if(intersects({polygon[0],polygon[i],polygon[i+1]}))return true;
    return false;
}
}
struct VirtualBaffleEnvironment::SolidRuntime {
    struct Baffle {collision::CollisionObjectPtr object;std::vector<V3> witnesses;std::shared_ptr<const BaffleApertureIndex> aperture;};
    struct Body {collision::CollisionObjectPtr object;std::shared_ptr<const BaffleMeshIndex> index;};
    collision::CollisionWorld world;
    std::vector<Baffle> baffles;std::vector<Body> bodies;
    std::mutex mutex;
};
std::vector<Triangle> VirtualBaffleEnvironment::finiteFaceTriangles(const rws_native_baffle::VirtualBaffle& geometry){return finiteFaces(geometry);}
void VirtualBaffleEnvironment::build(const simulation_runtime::ProjectSimulationRuntime& runtime){
    baffles_.clear();bodies_.clear();solids_.reset();error_.clear();trackSelection_=false;nlohmann::json settings=nlohmann::json::object();
    try {
        for(const auto& e:runtime.document().extensions)if(e.key==extensionKey)settings=nlohmann::json::parse(e.serializedPayload);
        if(!settings.value("enabled",true))return;
        trackSelection_=true;
        double thickness=.001,residual=settings.value("fit_tolerance_mm",100.)/1000.;
        for(const auto& object:runtime.objects()){
            if(object.objectType!="workpiece" || !object.collisionEnabled)continue;
            WorkpieceBaffle b;b.objectId=object.documentId;b.visible=settings.value("visible",true);b.selectionTransform=object.transform;
            b.selectionSourcePath=object.sourcePath.u8string();b.selectionScale=object.collisionScale;
            try {
                static std::mutex cacheMutex;static std::map<std::string,rws_native_baffle::NearestBoundaryBaffle> cache;
                const V3 origin=object.transform.inverse()*V3::Zero();
                if(!object.transform.matrix().allFinite() || !origin.allFinite())throw std::runtime_error("invalid workpiece world transform");
                std::ostringstream key;key<<"world_nearest_boundary_v1|"<<object.sourcePath.u8string()<<'|'<<std::filesystem::last_write_time(object.sourcePath).time_since_epoch().count()<<'|'<<std::filesystem::file_size(object.sourcePath)<<'|'<<std::setprecision(17)<<object.collisionScale<<'|'<<thickness<<'|'<<residual<<'|'<<origin.x()<<'|'<<origin.y()<<'|'<<origin.z();
                std::lock_guard<std::mutex> lock(cacheMutex);
                const auto cached=cache.find(key.str());
                if(cached!=cache.end()){b.geometry=cached->second;baffles_.push_back(std::move(b));continue;}
                ModelTrajPlan::ModelData data;auto tris=mesh(object.sourcePath.u8string(),V3::Constant(object.collisionScale));
                for(const auto& t:tris)for(const auto& p:t){data.mainModelData_.m_indices.push_back(static_cast<unsigned>(data.mainModelData_.m_vertices.size()/3));for(int j=0;j<3;++j)data.mainModelData_.m_vertices.push_back(float(p[j]));}
                b.geometry=rws_native_baffle::buildNearestBoundaryBaffle(data,origin,thickness,residual);
                if(cache.size()>=16)cache.clear();cache.emplace(key.str(),b.geometry);
            }catch(const std::exception& e){b.geometry.diagnostic=e.what();}
            baffles_.push_back(std::move(b));
        }
        if(std::none_of(baffles_.begin(),baffles_.end(),[](const auto& b){return b.geometry.enabled;}))return;
        for(const auto& robot:runtime.robots())for(const auto& entry:robot.model.links){const auto& link=entry.second;
            for(const auto& g:link.collisions){if(!g.enabled)continue;Body body;body.robotId=robot.documentId;body.link=link.name;body.local=g.T_part;body.margin=g.inflationMargin;if(!std::isfinite(body.margin)||body.margin<0)throw std::runtime_error("invalid collision inflation margin");
                switch(g.type){
                    case robot::RobotGeometryType::Mesh:body.triangles=mesh(g.meshPath,g.meshScale);break;
                    case robot::RobotGeometryType::Box:body.triangles=box(g.boxSize);break;
                    // Circumscribed boxes are conservative for analytic round primitives; never an inscribed mesh.
                    case robot::RobotGeometryType::Sphere:body.triangles=box(V3::Constant(2*g.radius));break;
                    case robot::RobotGeometryType::Cylinder:body.triangles=box(V3(2*g.radius,2*g.radius,g.length));break;
                    default:throw std::runtime_error("unsupported baffle collision element: "+link.name);
                }bodies_.push_back(std::move(body));
            }
            if(link.collisions.empty() && !link.visuals.empty())throw std::runtime_error("missing link collision geometry: "+link.name);
        }
        for(const auto& a:runtime.mountedAttachments())if(a.owner.valid && (a.kind=="tool" || a.kind=="gun" || a.type=="tool" || a.kind=="toolAttachment" || !a.visual.visualPath.empty())){
            Body body;body.attachmentId=a.documentId;body.robotId=a.owner.robotId;
            body.triangles=mesh(a.visual.visualPath.u8string(),V3::Constant(a.visual.visualScale));bodies_.push_back(std::move(body));
        }
        for(auto& body:bodies_)for(const auto& t:body.triangles)for(const auto& p:t){body.lower=body.lower.cwiseMin(p);body.upper=body.upper.cwiseMax(p);}
        if(bodies_.empty() && !runtime.robots().empty())throw std::runtime_error("no full-robot geometry available for baffle query");
        solids_=std::make_shared<SolidRuntime>();collision::ObjectID nextId=1;
        for(auto& b:baffles_){SolidRuntime::Baffle solid;
            if(b.geometry.enabled){const auto triangles=solidSurface(b.geometry,solid.witnesses);solid.object=collisionMesh(nextId++,triangles);solids_->world.addObject(solid.object);solid.aperture=std::make_shared<BaffleApertureIndex>(b.geometry);b.geometry.diagnostic="enabled: finite 10000 x 10000 x 1 mm solid minus nearest world-origin boundary interior";}
            solids_->baffles.push_back(std::move(solid));
        }
        for(const auto& body:bodies_){SolidRuntime::Body solid;solid.index=std::make_shared<BaffleMeshIndex>(body.triangles);
            solid.object=collisionMesh(nextId++,body.triangles);solids_->world.addObject(solid.object);solids_->bodies.push_back(std::move(solid));}

    }catch(const std::exception& e){error_=e.what();}
}
bool VirtualBaffleEnvironment::needsRebuild(const simulation_runtime::ProjectSimulationRuntime& runtime)const{
    if(!trackSelection_)return false;
    size_t count=0;
    for(const auto& object:runtime.objects()){
        if(object.objectType!="workpiece" || !object.collisionEnabled)continue;
        ++count;
        const auto b=std::find_if(baffles_.begin(),baffles_.end(),[&](const auto& value){return value.objectId==object.documentId;});
        if(b==baffles_.end() || !object.transform.matrix().allFinite() ||
           b->selectionSourcePath!=object.sourcePath.u8string() || b->selectionScale!=object.collisionScale ||
           (b->selectionTransform.matrix().array()!=object.transform.matrix().array()).any())return true;
    }
    return count!=baffles_.size();
}
bool VirtualBaffleEnvironment::validState(const simulation_runtime::ProjectSimulationRuntime& runtime,double clearance,std::string& reason,std::vector<VirtualBaffleContact>* contacts)const{
    reason.clear();if(contacts)contacts->clear();
    if(!error_.empty()){reason="virtual_baffle_unavailable: "+error_;return false;}
    if(needsRebuild(runtime)){reason="virtual_baffle_stale_workpiece_pose: rebuild nearest world-origin boundary";return false;}
    if(!std::isfinite(clearance)||clearance<0){reason="virtual_baffle_invalid_clearance";return false;}
    if(!solids_)return true;
    // Capture mutable FK/attachment state before the immutable geometry region.
    std::vector<Eigen::Isometry3d> bodyWorld(bodies_.size());
    for(size_t i=0;i<bodies_.size();++i){const auto& body=bodies_[i];
        if(body.attachmentId.empty()){const auto* robot=runtime.robot(body.robotId);if(!robot||!robot->instance){reason="baffle robot missing";return false;}bodyWorld[i]=robot->instance->getLinkTransform(body.link)*body.local;}
        else {const auto* a=runtime.mountedAttachment(body.attachmentId);if(!a){reason="baffle tool missing";return false;}bodyWorld[i]=a->transform.worldVisual;}
    }
    for(size_t bi=0;bi<baffles_.size();++bi){const auto& b=baffles_[bi];if(!b.geometry.enabled)continue;
        const auto* object=runtime.object(b.objectId);if(!object){reason="virtual_baffle_workpiece_missing";return false;}
        const auto fromWorld=object->transform.inverse();
        struct PairResult{bool hit=false;std::string error;};
        std::vector<PairResult> results(bodies_.size());
        std::atomic<size_t> firstHit{bodies_.size()};
        const int workers=static_cast<int>(std::max<size_t>(1,std::min(bodies_.size(),static_cast<size_t>(detail::collisionWorkerCount()))));
        const bool parallel=bodies_.size()>=8&&!omp_in_parallel();
        #pragma omp parallel for num_threads(workers) schedule(dynamic,1) if(parallel)
        for(std::ptrdiff_t ordinal=0;ordinal<static_cast<std::ptrdiff_t>(bodies_.size());++ordinal){
            const size_t i=static_cast<size_t>(ordinal);
            if(!contacts&&i>firstHit.load())continue;
            try{
            const auto& body=bodies_[i];const auto& cached=solids_->bodies[i];const auto& world=bodyWorld[i];
            const Eigen::Isometry3d tf=fromWorld*world;const double margin=clearance+body.margin;
            double minZ=1e300,maxZ=-1e300,minX=1e300,maxX=-1e300,minY=1e300,maxY=-1e300;
            for(int corner=0;corner<8;++corner){V3 p;for(int j=0;j<3;++j)p[j]=corner&(1<<j)?body.upper[j]:body.lower[j];const V3 v=tf*p-b.geometry.center;
                const double x=b.geometry.axisX.dot(v),y=b.geometry.axisY.dot(v),z=b.geometry.normal.dot(v);
                minZ=std::min(minZ,z);maxZ=std::max(maxZ,z);minX=std::min(minX,x);maxX=std::max(maxX,x);minY=std::min(minY,y);maxY=std::max(maxY,y);}
            const double half=b.geometry.thickness*.5+margin,pad=1e-8+1e-9;
            if(minZ>half+pad||maxZ<-half-pad||minX>baffleHalfExtent+margin+pad||maxX<-baffleHalfExtent-margin-pad||minY>baffleHalfExtent+margin+pad||maxY<-baffleHalfExtent-margin-pad)continue;
            bool hit=false;
            // CPU BVH visits only triangles near the finite slab. The same
            // exact aperture/clearance predicate and enclosure check remain.
            if(!hit)hit=cached.index->slab(body.triangles,tf,b.geometry.normal,b.geometry.center,half,[&](const Triangle& local){
                Triangle t;for(int k=0;k<3;++k)t[k]=tf*local[k];return finiteIntersection(b.geometry,t,margin,solids_->baffles[bi].aperture.get());});
            if(!hit){
                const auto bounds=cached.index->bounds(body.triangles,tf);
                // Ordinary triangle-mesh collision does not detect complete
                // solid containment. Every filled planar cell has a witness.
                for(const auto& p:solids_->baffles[bi].witnesses)
                    if((p.array()>=bounds.first.array()).all()&&(p.array()<=bounds.second.array()).all()&&cached.index->contains(body.triangles,tf,p)){hit=true;break;}
            }
            results[i].hit=hit;
            if(hit){size_t prior=firstHit.load();while(i<prior&&!firstHit.compare_exchange_weak(prior,i)){};}
            }catch(const std::exception& e){results[i].error=e.what();size_t prior=firstHit.load();while(i<prior&&!firstHit.compare_exchange_weak(prior,i)){};}
            catch(...){results[i].error="unknown BVH query failure";size_t prior=firstHit.load();while(i<prior&&!firstHit.compare_exchange_weak(prior,i)){};}
        }
        // Commit in source order: identical contact identity and first reason
        // regardless of OpenMP scheduling. Exceptions always fail closed.
        for(size_t i=0;i<results.size();++i){const auto& body=bodies_[i];
            if(!results[i].error.empty()){reason="virtual_baffle_collision_query_failed: "+results[i].error;return false;}
            if(!results[i].hit)continue;
            if(reason.empty())reason="virtual_baffle_collision: "+b.objectId+" / "+body.robotId+" / "+(body.attachmentId.empty()?body.link:body.attachmentId);
            if(!contacts)return false;
            contacts->push_back({b.objectId,body.robotId,body.link,body.attachmentId});
        }
    }return !contacts||contacts->empty();
}
nlohmann::json VirtualBaffleEnvironment::status()const{
    nlohmann::json out={{"enabled",true},{"thickness_mm",1.},{"infinite",false},{"width_mm",10000},{"height_mm",10000},{"collision_representation","finite solid mesh; immutable CPU BVH/OpenMP narrow phase, containment and conservative clearance"},{"primitive_policy","round primitives use conservative circumscribed boxes"},{"error",error_},{"objects",nlohmann::json::array()}};
    out["generation_strategy"]="world_nearest_boundary_plane_v1";out["selection_origin_world_mm"]={0,0,0};
    for(const auto& b:baffles_){
        const V3 center=b.selectionTransform*b.geometry.center,normal=b.selectionTransform.linear()*b.geometry.normal;
        out["objects"].push_back({{"object_id",b.objectId},{"enabled",b.geometry.enabled},{"visible",b.visible},{"thickness_mm",b.geometry.thickness*1000},{"diagnostic",b.geometry.diagnostic},{"boundary_count",b.geometry.topology.loopCount},{"branches",b.geometry.topology.branchVertices},{"fit_rms_mm",b.geometry.rmsResidual*1000},{"fit_max_mm",b.geometry.maxResidual*1000},{"section_count",b.geometry.contours.size()},
            {"selected_boundary_index",b.geometry.selectedBoundary},{"selected_boundary_points",b.geometry.selectedBoundaryPointCount},{"selected_boundary_distance_world_mm",b.geometry.selectedBoundaryDistance*1000},
            {"plane_center_world_mm",{center.x()*1000,center.y()*1000,center.z()*1000}},{"plane_normal_world",{normal.x(),normal.y(),normal.z()}}});
    }return out;
}
}
