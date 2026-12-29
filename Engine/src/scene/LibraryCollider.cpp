#include "scene/World.h"
#include "scene/PieceLibrary.h"
#include <BulletCollision/CollisionShapes/btConcaveShape.h>
#include <LinearMath/btAabbUtil2.h>
#include <algorithm>
#include <array>
#include <limits>

namespace Flux {
namespace {
using V=glm::vec3;
btVector3 toBt(V a){return {a.x,a.y,a.z};}
V fromBt(const btVector3& a){return {a.x(),a.y(),a.z()};}
V safeScale(V s){
    for(int k=0;k<3;++k) if(std::abs(s[k])<.0001f)s[k]=std::copysign(.0001f,s[k]);
    return s;
}

// No second copy of the scanned environment or per-instance Bullet BVH.
// Bullet transforms the query into body space. The library stores source space.
class LibraryShape final:public btConcaveShape {
    std::shared_ptr<const PieceLibrary> library;
    int part;
    V center,half;
    btVector3 scale;
public:
    LibraryShape(std::shared_ptr<const PieceLibrary> lib,int index,V size)
        :library(std::move(lib)),part(index),scale(toBt(safeScale(size))){
        const auto& p=*library->get(part);
        center=p.center();half=.5f*glm::abs(p.upper-p.lower);
        // CUSTOM_CONCAVE_SHAPE_TYPE is reserved by Bullet's SDF algorithm.
        m_shapeType=FAST_CONCAVE_MESH_PROXYTYPE;
        setMargin(.001f);
    }
    const char* getName()const override{return "FluxLibraryMesh";}
    void setLocalScaling(const btVector3& s) override{scale=toBt(safeScale(fromBt(s)));}
    const btVector3& getLocalScaling()const override{return scale;}
    void calculateLocalInertia(btScalar,btVector3& inertia)const override{inertia.setZero();}
    void getAabb(const btTransform& t,btVector3& lo,btVector3& hi)const override{
        btTransformAabb(toBt(half)*scale.absolute(),getMargin(),t,lo,hi);
    }
    void processAllTriangles(btTriangleCallback* callback,const btVector3& a,const btVector3& b)const override{
        const V s=fromBt(scale);
        const V v0=fromBt(a)/s+center,v1=fromBt(b)/s+center;
        const V lo=glm::min(v0,v1)-.0001f,hi=glm::max(v0,v1)+.0001f;
        const bool flip=s.x*s.y*s.z<0;
        library->visitSolid(part,lo,hi,[&](int i,V x,V y,V z){
            if(glm::any(glm::greaterThan(glm::min(x,glm::min(y,z)),hi)) ||
               glm::any(glm::lessThan(glm::max(x,glm::max(y,z)),lo)))return;
            if(flip)std::swap(y,z);
            btVector3 face[3]={toBt((x-center)*s),toBt((y-center)*s),toBt((z-center)*s)};
            callback->processTriangle(face,part,i);
        });
    }
};
}

void World::setPieceLibrary(std::shared_ptr<const PieceLibrary> library){
    if(library==pieceLibrary)return;
    pieceLibrary=std::move(library);
    const auto previous=restoring;
    restoring=true;
    for(auto& obj:objects)if(obj.mesh.shape==ObjectShape::SetPiece &&
        !obj.character.enabled && !obj.softbody.enabled &&
        (!obj.collider.enabled || obj.collider.shape==ColliderShape::Mesh))
        rebuildPhysicsBody(obj);
    restoring=previous;
    rebuildConstraints();
}

bool World::automaticMesh(const SceneObject& obj)const{
    return obj.mesh.shape==ObjectShape::SetPiece && !obj.collider.enabled &&
        obj.mesh.libraryCollision && obj.mesh.enabled && pieceLibrary &&
        pieceLibrary->solid(obj.mesh.part);
}

btCollisionShape* World::libraryShape(const SceneObject& obj,V scale,bool convex){
    const int part=obj.mesh.part;
    if(!pieceLibrary || !pieceLibrary->solid(part))return nullptr;
    if(!convex)return new LibraryShape(pieceLibrary,part,scale);

    // Keep a bounded support hull for moving props, even for dense scans.
    const auto& mesh=*pieceLibrary->get(part);
    std::array<V,26> directions,points{};
    std::array<float,26> maxima;maxima.fill(-std::numeric_limits<float>::max());
    int n=0;
    for(int x=-1;x<=1;x++)for(int y=-1;y<=1;y++)for(int z=-1;z<=1;z++)
        if(x||y||z)directions[n++]=V(x,y,z);
    auto sample=[&](V v){
        v=(v-mesh.center())*scale;
        for(int i=0;i<n;++i){
            float d=glm::dot(v,directions[i]);
            if(d>maxima[i]){points[i]=v;maxima[i]=d;}
        }
    };
    pieceLibrary->visitSolid(part,mesh.lower,mesh.upper,[&](int,V a,V b,V c){
        sample(a);sample(b);sample(c);
    });
    auto* hull=new btConvexHullShape();
    for(auto v:points)hull->addPoint(toBt(v),false);
    hull->setMargin(.004f);
    hull->recalcLocalAabb();
    return hull;
}
} // namespace Flux

