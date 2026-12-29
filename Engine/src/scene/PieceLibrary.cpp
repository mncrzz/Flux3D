#include "scene/PieceLibrary.h"
#include "scene/World.h"
#include <algorithm>
#include <cstring>
#include <fstream>
#include <set>
#include <stdexcept>
#include <iostream>
#include <iomanip>
#include <unordered_map>

namespace Flux {
using namespace Environment;
using glm::mat4;
using glm::vec4;
namespace {
HitSurface classify(const Material& m) {
    std::string s(m.maps, std::find(m.maps,m.maps+sizeof(m.maps),'\0'));
    if (m.surface==Wood || s.find("wood")!=s.npos || s.find("timber")!=s.npos ||
        s.find("cardboard")!=s.npos) return HitSurface::Wood;
    if (m.surface==Glass || m.surface==Emitter) return HitSurface::Glass;
    if (m.surface==Rubber || s.find("tyre")!=s.npos || s.find("trashbag")!=s.npos)
        return HitSurface::Rubber;
    if (m.surface==Steel || m.surface==Stripes || s.find("wire")!=s.npos ||
        (m.surface==Prop && s.find("concrete")==s.npos && s.find("cement")==s.npos &&
         s.find("facade")==s.npos)) return HitSurface::Steel;
    return HitSurface::Masonry;
}
vec3 reciprocal(vec3 d) {
    for(int k=0;k<3;++k) d[k] = std::abs(d[k])<1e-10f ? 1.e10f : 1.f/d[k];
    return d;
}
bool overlaps(vec3 lo, vec3 hi, vec3 origin, vec3 inv, float limit) {
    vec3 a=(lo-origin)*inv, b=(hi-origin)*inv;
    vec3 start=glm::min(a,b), end=glm::max(a,b);
    return std::max(std::max(start.x,start.y),std::max(start.z,0.f)) <=
           std::min(std::min(end.x,end.y),std::min(end.z,limit));
}
bool atRest(const glm::mat4& m) {
    for (int i=0;i<4;i++) for(int j=0;j<4;j++)
        if(std::abs(m[i][j] - float(i==j))>0.00002f) return false;
    return true;
}
// Clip against the top and bottom of the walking cylinder, then check its
// circular footprint against the projection of the surviving convex polygon.
bool crossesWalker(glm::vec3 a,glm::vec3 b,glm::vec3 c,float height) {
    constexpr float radius=.215f;
    glm::vec3 v[2][8]={{a,b,c}};
    int count=3;
    for(int pass=0;pass<2 && count;++pass) {
        int out=0;
        auto* p=v[pass];
        auto* q=v[1-pass];
        auto dist=[&](glm::vec3 k){return pass ? height-k.y : k.y-.237f;};
        for(int i=0;i<count;++i) {
            glm::vec3 a0=p[i], a1=p[(i+1)%count];
            float s=dist(a0), t=dist(a1);
            if(s>=0) q[out++]=a0;
            if((t<0)!=(s<0)) q[out++]=glm::mix(a0,a1,s/(s-t));
        }
        count=out;
    }
    bool left=false,right=false;
    for(int i=0;i<count;++i) {
        auto point=[&](int j){return glm::vec2(v[0][j].x,v[0][j].z);};
        glm::vec2 x=point(i), d=point((i+1)%count)-x;
        glm::vec2 nearest=x-d*glm::clamp(glm::dot(x,d)/std::max(glm::dot(d,d),1.e-12f),0.f,1.f);
        if(glm::dot(nearest,nearest)<radius*radius) return true;
        float side=x.x*d.y-x.y*d.x;
        left|=side>1.e-8f;
        right|=side<-1.e-8f;
    }
    return left!=right;
}
}

void PieceLibrary::load(const std::filesystem::path& file, const std::vector<Vertex>& v,
                        std::vector<U32>& index, const std::vector<Group>& groups,
                        const std::vector<Material>& materials, bool editable) {
    static_assert(sizeof(Part)==124 && sizeof(Segment)==16);
    if (!editable) {
        for(auto& g:groups) draws.push_back({g,-1});
        return;
    }
    meshFile=file;
    meshFile.replace_extension(".fluxmesh");
    std::ifstream input(file,std::ios::binary);
    U32 h[5]{};
    if (!input.read(reinterpret_cast<char*>(h),sizeof(h)) || std::memcmp(h,"FPT1",4) ||
        h[1]!=v.size() || h[2]!=index.size() || !h[3] || h[3]>200000 || h[4]>index.size()/3)
        throw std::runtime_error("Invalid object library: "+file.u8string());
    parts.resize(1+h[3]);
    segments.resize(h[4]);
    colliders.resize(parts.size());
    if(!input.read(reinterpret_cast<char*>(parts.data()+1),h[3]*sizeof(Part)) ||
       !input.read(reinterpret_cast<char*>(segments.data()),h[4]*sizeof(Segment)))
        throw std::runtime_error("Truncated object library");
    std::set<std::string> unique;
    for(size_t i=1;i<parts.size();i++) {
        Part& p=parts[i];
        p.label[63]=p.category[31]=0;
        if(p.inPalette && unique.emplace(p.label).second) catalog.push_back(int(i));
    }
    std::sort(catalog.begin(),catalog.end(),[&](int a,int b){
        return std::strcmp(parts[a].label,parts[b].label)<0;
    });
    position.reserve(v.size());
    for(const auto& vert:v) position.push_back(vert.position);
    index.swap(indices);
    size_t cursor=0;
    for(auto& s:segments) {
        if(s.first!=cursor || !s.count || s.count%3 || s.group>=groups.size() || !s.part ||
           s.part>=parts.size() || cursor+s.count>indices.size() || s.first<groups[s.group].first ||
           cursor+s.count>groups[s.group].first+groups[s.group].count)
            throw std::runtime_error("Object library does not match baked geometry");
        cursor+=s.count;
        auto& m=materials.at(groups[s.group].material);
        auto material=classify(m);
        bool permeable=(m.surface==Foliage && material!=HitSurface::Steel) || m.surface==Stencil;
        // A second bounds test for small triangle clusters makes interactive
        // picking fast even for scan data with hundreds of thousands of faces.
        constexpr U32 chunk=3*64;
        for(U32 start=s.first;start<cursor;start+=chunk) {
            U32 stop=std::min(start+chunk,U32(cursor));
            vec3 lo(1.e20f), hi(-1.e20f);
            for (U32 j=start;j<stop;++j) {
                if(indices[j]>=position.size())throw std::runtime_error("Invalid object vertex index");
                vec3 p=position[indices[j]];
                lo=glm::min(lo,p);
                hi=glm::max(hi,p);
            }
            colliders[s.part].push_back({lo-.00008f,hi+.00008f,start,stop-start,material,permeable});
        }
    }
    if(cursor!=indices.size()) throw std::runtime_error("Incomplete object library");
    std::cout << "Editable mesh library: " << size() << " objects, " << catalog.size() << " prefabs\n";
}

bool PieceLibrary::sync(const World& world,const std::vector<Group>& groups) {
    if(parts.empty()) return false;
    bool modified = version==0;
    size_t used=0;
    for(auto& obj:world.getObjects()) {
        if(!obj.mesh.enabled || obj.mesh.shape!=ObjectShape::SetPiece || !world.isGloballyActive(obj.id)) continue;
        auto* p=get(obj.mesh.part);
        if(!p) continue;
        mat4 model=glm::translate(world.getRenderMatrix(obj.id),-p->center());
        if (atRest(model)) model=mat4(1);
        if(used==instances.size()) instances.emplace_back();
        Instance& slot=instances[used++];
        if(slot.id==obj.id && slot.part==obj.mesh.part && slot.model==model &&
           slot.tint==obj.mesh.albedo && slot.castsShadow==obj.mesh.castsShadow &&
           slot.surface==obj.mesh.materialOverride && slot.graph==obj.mesh.materialGraph && slot.tiling==obj.mesh.uvTiling) continue;
        modified=true;
        slot.id=obj.id;
        slot.part=obj.mesh.part;
        slot.model=model;
        slot.tint=obj.mesh.albedo;
        slot.castsShadow=obj.mesh.castsShadow;
        slot.surface=obj.mesh.materialOverride;
        slot.graph=obj.mesh.materialGraph;
        slot.tiling=obj.mesh.uvTiling;
        slot.inverse=glm::inverse(model);
        vec3 center=vec3(model*vec4(p->center(),1.f)), radius=(p->upper-p->lower)*.5f;
        vec3 r=glm::abs(vec3(model[0]))*radius.x+glm::abs(vec3(model[1]))*radius.y+
               glm::abs(vec3(model[2]))*radius.z;
        slot.lower=center-r-.00008f;
        slot.upper=center+r+.00008f;
    }
    if(used!=instances.size()) { instances.resize(used); modified=true; }
    if(!modified)return false;
    ++version;
    draws.clear();
    changedBounds.clear();
    // Batch untouched ranges exactly as in the original cook. Only edited,
    // removed or duplicated instances split a draw.
    std::vector<int> heads(parts.size(),-1), next(used,-1);
    std::vector<uint8_t> untouched(parts.size());
    for(size_t i=0;i<used;i++) {
        auto& b=instances[i];
        next[i]=heads[b.part];
        heads[b.part]=int(i);
        if(b.model==mat4(1)) untouched[b.part]=1;
        else changedBounds.push_back({b.lower,b.upper});
    }
    for(size_t i=1;i<parts.size();i++) if(!untouched[i]) changedBounds.push_back({parts[i].lower,parts[i].upper});
    U32 previous=~U32(0);
    for(const auto& range:segments) {
        for(int i=heads[range.part];i>=0;i=next[i]) {
            auto& item=instances[i];
            bool common=item.model==mat4(1) && item.tint==vec3(1) && item.castsShadow &&
                        item.surface.empty() && item.graph.empty() && item.tiling==glm::vec2(1);
            if(common && previous==range.group && !draws.empty() && draws.back().instance<0 &&
               draws.back().first+draws.back().count==range.first) {
                draws.back().count+=range.count;
                continue;
            }
            auto group=groups[range.group];
            group.first=range.first;
            group.count=range.count;
            if(!common) { group.lower=item.lower; group.upper=item.upper; }
            draws.push_back({group,common?-1:i});
            previous=range.group;
        }
    }
    return modified;
}

SceneObject* PieceLibrary::spawn(World& world,int partId,vec3 bottom) const {
    const auto* part=get(partId);
    if(!part) return nullptr;
    bottom.y+=(part->upper.y-part->lower.y)*.5f;
    auto* o=world.createObject(part->label,ObjectShape::SetPiece,bottom,vec3(1));
    o->mesh.albedo=vec3(1);
    o->mesh.part=partId;
    world.rebuildPhysicsBody(*o);
    return o;
}

SceneObject* PieceLibrary::addGroup(World& world,const std::vector<int>& keys) const {
    if(keys.empty())return nullptr;
    std::vector<SceneObject> batch;
    batch.reserve(keys.size()+1);
    auto folder=[&](const char* name,int parent){
        auto& node=batch.emplace_back();
        node.id=int(batch.size());
        node.parentId=parent;
        node.name=name;
        node.mesh.enabled=node.collider.enabled=false;
        node.mesh.shape=ObjectShape::Empty;
        return node.id;
    };
    int root=folder("Environment",0);
    std::unordered_map<std::string,int> categories;
    for(int key:keys){
        auto* part=get(key);
        if(!part)return nullptr;
        int& parent=categories[part->category];
        if(!parent)parent=folder(part->category,root);
        auto& item=batch.emplace_back();
        item.id=int(batch.size());
        item.parentId=parent;
        item.name=part->label;
        item.position=part->center();
        item.mesh.shape=ObjectShape::SetPiece;
        item.mesh.part=key;
        item.mesh.albedo=vec3(1);
        item.collider.enabled=false;
    }
    return world.insertSubtree(std::move(batch),0,false);
}

bool PieceLibrary::writeObj(int part,std::ostream& out) const {
    auto* entry=get(part);
    if(!entry)return false;
    std::ifstream input(meshFile,std::ios::binary);
    Header header{};
    if(!input.read(reinterpret_cast<char*>(&header),sizeof(header)) || std::memcmp(header.magic,"FEN1",4) ||
       header.vertices!=position.size() || header.indices!=indices.size())return false;
    const auto offset=sizeof(header)+header.materials*sizeof(Material)+header.groups*sizeof(Group)+
                      header.lights*sizeof(Light);
    std::vector<U32> keys;
    visitMesh(part,[&](U32 start,U32 count,U32){
        keys.insert(keys.end(),indices.begin()+start,indices.begin()+start+count);
    });
    if(keys.empty())return false;
    std::sort(keys.begin(),keys.end());
    keys.erase(std::unique(keys.begin(),keys.end()),keys.end());
    // Read only this part's vertex spans. Physics keeps positions but discards the UVs and normals.
    std::vector<Vertex> vertices(keys.size());
    for(size_t begin=0,end;begin<keys.size();begin=end){
        end=begin+1;
        while(end<keys.size() && keys[end]==keys[end-1]+1)++end;
        input.seekg(offset+keys[begin]*sizeof(Vertex));
        if(!input.read(reinterpret_cast<char*>(&vertices[begin]),(end-begin)*sizeof(Vertex)))return false;
    }
    out.imbue(std::locale::classic());
    out<<std::setprecision(9)<<"o Part_"<<part<<'\n';
    for(auto& v:vertices){
        auto p=v.position-entry->center();
        out<<"v "<<p.x<<' '<<p.y<<' '<<p.z<<'\n';
    }
    for(auto& v:vertices)out<<"vt "<<v.uv.x<<' '<<v.uv.y<<'\n';
    auto normal=[](U32 packed){
        int n=int(packed&1023);
        return std::max(-1.f,float(n>=512?n-1024:n)/511.f);
    };
    for(auto& v:vertices)
        out<<"vn "<<normal(v.normal)<<' '<<normal(v.normal>>10)<<' '<<normal(v.normal>>20)<<'\n';
    visitMesh(part,[&](U32 first,U32 count,U32 group){
        out<<"g Surface_"<<group<<'\n';
        for(U32 i=first;i<first+count;i+=3){
            out<<'f';
            for(int j=0;j<3;++j){
                auto index=1+(std::lower_bound(keys.begin(),keys.end(),indices[i+j])-keys.begin());
                out<<' '<<index<<'/'<<index<<'/'<<index;
            }
            out<<'\n';
        }
    });
    return out.good();
}

bool PieceLibrary::editedAt(vec3 p) const {
    for(const auto& b:changedBounds) {
        if(p.x>b.lo.x-.31f && p.x<b.hi.x+.31f && p.z>b.lo.z-.31f && p.z<b.hi.z+.31f &&
           p.y>b.lo.y-1.83f && p.y<b.hi.y+.34f) return true;
    }
    return false;
}

bool PieceLibrary::canStand(vec3 foot,float height,float& ground) const {
    // Outside modified regions we keep using the precomputed walk map. At an
    // edit, find actual support and check both moved and untouched geometry.
    auto support=trace(foot+vec3(0,.252f,0),vec3(0,-1,0),.57f,true);
    if(!support.hit || support.normal.y<.51f) return false;
    foot.y=support.point.y;
    vec3 half(.216f,.5f*height,.216f), center=foot+vec3(0,half.y,0);
    for (const auto& inst:instances) {
        if(glm::any(glm::lessThan(inst.upper,center-half)) ||
           glm::any(glm::greaterThan(inst.lower,center+half))) continue;
        auto inv=glm::mat3(inst.inverse);
        vec3 size=glm::abs(inv[0])*half.x+glm::abs(inv[1])*half.y+glm::abs(inv[2])*half.z;
        vec3 p=vec3(inst.inverse*vec4(center,1));
        for(const auto& leaf:colliders[inst.part]) {
            if(leaf.skipWalk ||
               glm::any(glm::lessThan(leaf.hi,p-size)) ||
               glm::any(glm::greaterThan(leaf.lo,p+size))) continue;
            auto vertex=[&](U32 j){return vec3(inst.model*vec4(position[indices[j]],1))-foot;};
            for(U32 j=leaf.first;j<leaf.first+leaf.count;j+=3)
                if(crossesWalker(vertex(j),vertex(j+1),vertex(j+2),height)) return false;
        }
    }
    ground=foot.y;
    return true;
}

RaycastHit PieceLibrary::trace(vec3 origin, vec3 ray, float limit, bool walking,int skip) const {
    RaycastHit result;
    result.distance=limit;
    vec3 inv=reciprocal(ray);
    for(const auto& inst:instances) {
        if (inst.id==skip || !overlaps(inst.lower,inst.upper,origin,inv,result.distance)) continue;
        vec3 start=vec3(inst.inverse*vec4(origin,1));
        vec3 dir=glm::mat3(inst.inverse)*ray;
        vec3 localInv=reciprocal(dir);
        for(const auto& chunk:colliders[inst.part]) {
            if(walking && chunk.skipWalk) continue;
            if(!overlaps(chunk.lo,chunk.hi,start,localInv,result.distance)) continue;
            U32 end=chunk.first+chunk.count;
            for(U32 j=chunk.first;j<end;j+=3) {
                vec3 a=position[indices[j]],b=position[indices[j+1]],c=position[indices[j+2]];
                vec3 e1=b-a, e2=c-a, p=glm::cross(dir,e2);
                float det=glm::dot(e1,p);
                if(std::abs(det)<1.e-10f) continue;
                vec3 s=start-a;
                float u=glm::dot(s,p)/det;
                if(u<0 || u>1) continue;
                vec3 q=glm::cross(s,e1);
                float v=glm::dot(dir,q)/det;
                if(v<0 || u+v>1) continue;
                float t=glm::dot(e2,q)/det;
                if(t<.00015f || t>=result.distance) continue;
                vec3 normal=glm::normalize(glm::transpose(glm::mat3(inst.inverse))*glm::cross(e1,e2));
                result={true,inst.id,origin+ray*t,det>0?normal:-normal,t,chunk.surface};
            }
        }
    }
    return result;
}
} // namespace Flux
