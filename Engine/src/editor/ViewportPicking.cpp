#include "editor/EditorUI.h"
#include "editor/StudioWidgets.h"
#include "renderer/EnvironmentRenderer.h"
#include "renderer/RenderSystem.h"
#include <imgui.h>
#include <algorithm>
#include <cmath>

namespace Flux {
namespace {
using V=glm::vec3;
constexpr float epsilon=1.e-6f;
struct Ray{
    V p,d;
    bool bounds(V lo,V hi,float maxDistance,float& distance)const{
        float a=-1.e30f,b=1.e30f;
        for(int i=0;i<3;i++){
            if(std::abs(d[i])<1.e-10f){
                if(p[i]<lo[i] || p[i]>hi[i])return false;
                continue;
            }
            float l=(lo[i]-p[i])/d[i],h=(hi[i]-p[i])/d[i];
            a=std::max(a,std::min(l,h));b=std::min(b,std::max(l,h));
            if(a>b)return false;
        }
        distance=a>epsilon?a:b;
        return b>epsilon && a<maxDistance;
    }
    float triangle(V a,V b,V c)const{
        auto e=b-a,f=c-a,h=glm::cross(d,f);
        float det=glm::dot(e,h);
        if(std::abs(det)<1.e-11f)return -1;
        V s=p-a;
        float u=glm::dot(s,h)/det;
        if(u<0 || u>1)return -1;
        auto q=glm::cross(s,e);
        float v=glm::dot(d,q)/det;
        if(v<0 || u+v>1)return -1;
        return glm::dot(f,q)/det;
    }
    float round(bool cylinder,float radius=.5f)const{
        V x=p,y=d;
        if(cylinder)x.y=y.y=0;
        float a=glm::dot(y,y),b=glm::dot(x,y),c=glm::dot(x,x)-radius*radius;
        auto disc=b*b-a*c;
        float best=1.e30f;
        if(a>1.e-14f && disc>=0){
            float delta=std::sqrt(disc);
            for(float t:{(-b-delta)/a,(-b+delta)/a})
                if(t>epsilon && (!cylinder || std::abs(p.y+t*d.y)<=.5f))best=std::min(best,t);
        }
        if(cylinder && std::abs(d.y)>epsilon)for(float cap:{-.5f,.5f}){
            float t=(cap-p.y)/d.y;
            V r=x+t*y;
            if(t>epsilon && glm::dot(r,r)<=radius*radius)best=std::min(best,t);
        }
        return best;
    }
};
}

RaycastHit EditorUI::pickVisible(const World& world,RenderSystem& renderer,V origin,V dir,bool icons)const{
    RaycastHit hit;hit.distance=250.f;
    if(auto* env=renderer.getEnvironment())hit=env->library().trace(origin,dir,hit.distance);
    for(const auto& item:world.getObjects()){
        const auto shape=item.mesh.shape;
        if(shape==ObjectShape::SetPiece)continue;
        bool geometry=item.mesh.enabled && shape!=ObjectShape::Empty;
        bool handles=icons && (item.light.enabled || item.camera.enabled || item.forceField.enabled);
        if((!geometry && !handles) || !world.isGloballyActive(item.id))continue;
        auto accept=[&](float t){
            if(t<=epsilon || t>=hit.distance)return;
            hit.hit=true;hit.objectId=item.id;hit.distance=t;
            hit.point=origin+dir*t;
        };
        auto m=world.getRenderMatrix(item.id);
        if(handles)accept(Ray{origin-V(m[3]),dir}.round(false,.22f));
        if(!geometry)continue;
        const auto& soft=item.softbody;
        if(soft.enabled && !soft.renderVerts.empty()){
            const auto& v=soft.renderVerts;
            for(size_t i=2;i<v.size();i+=3)
                accept(Ray{origin,dir}.triangle(v[i-2].pos,v[i-1].pos,v[i].pos));
            continue;
        }
        if(std::abs(glm::determinant(m))<1.e-12f)continue;
        auto inv=glm::inverse(m);
        // Keep the length of the local direction. The hit parameter therefore
        // remains a distance in world metres across arbitrary parent scales.
        Ray ray{V(inv*glm::vec4(origin,1)),glm::mat3(inv)*dir};
        float t=0;
        switch(shape){
            case ObjectShape::Sphere:accept(ray.round(false));break;
            case ObjectShape::Cylinder:accept(ray.round(true));break;
            case ObjectShape::Box:
                if(ray.bounds(V(-.5f),V(.5f),hit.distance,t))accept(t);
                break;
            case ObjectShape::Plane:
                if(ray.bounds({-.5f,0,-.5f},{.5f,0,.5f},hit.distance,t))accept(t);
                break;
            case ObjectShape::CustomModel:
                if(auto* asset=renderer.getOrLoadModel(item.mesh.modelPath,false)){
                    for(const auto& mesh:asset->rawMeshes){
                        if(!ray.bounds(mesh.lower,mesh.upper,hit.distance,t))continue;
                        const auto& v=mesh.positions;
                        const auto& idx=mesh.indices;
                        for(size_t i=2;i<idx.size();i+=3)
                            accept(ray.triangle(v[idx[i-2]],v[idx[i-1]],v[idx[i]]));
                    }
                }
                break;
            default:break;
        }
    }
    return hit;
}

void EditorUI::applySurface(SceneObject& object,const std::string& name,bool record){
    auto& mesh=object.mesh;
    if(!mesh.enabled || mesh.shape==ObjectShape::Empty)return;
    if(mesh.materialOverride==name && mesh.materialGraph.empty())return;
    if(record){history.finish();history.edit(History::Properties(object));}
    if(mesh.shape!=ObjectShape::SetPiece && !name.empty() && mesh.materialOverride.empty()){
        mesh.albedo=V(1);mesh.roughness=1;mesh.metallic=1;
        mesh.emissionStrength=0;
    }
    mesh.materialOverride=name;
    mesh.materialGraph.clear();
    if(record){history.finish();choose(object.id);notice("Applied "+name+" to "+object.name);}
}

void EditorUI::surfacePicker(SceneObject& obj,RenderSystem& renderer){
    auto* env=renderer.getEnvironment();
    if(!env)return;
    auto& mesh=obj.mesh;
    const auto& choices=env->swatches();
    const auto& material=mesh.materialOverride;
    const bool piece=mesh.shape==ObjectShape::SetPiece;
    Studio::field("Material");
    if(ImGui::BeginCombo("##pbr",material.empty()?(piece?"Original":"Standard"):material.c_str())){
        if(ImGui::Selectable(piece?"Original":"Standard",material.empty())){
            if(!piece && !material.empty()){mesh.roughness=.65f;mesh.metallic=0;}
            mesh.materialOverride.clear();
        }
        for(const auto& mat:choices){
            ImGui::Image((ImTextureID)mat.thumbnail,{28,28});ImGui::SameLine();
            if(ImGui::Selectable(mat.name.c_str(),material==mat.name,0,{0,28}))applySurface(obj,mat.name,false);
        }
        ImGui::EndCombo();
    }
    if(ImGui::BeginDragDropTarget()){
        if(auto* p=ImGui::AcceptDragDropPayload("FLUX_PBR"))applySurface(obj,static_cast<const char*>(p->Data),false);
        ImGui::EndDragDropTarget();
    }
    ImGui::PopID();
    for(const auto& mat:choices)if(mat.name==material){
        ImGui::Image((ImTextureID)mat.thumbnail,{64,64});ImGui::SameLine();
        ImGui::BeginGroup();
        ImGui::TextDisabled("%u x %u  /  BC7",mat.size,mat.size);
        if(ImGui::Button("Browse materials"))ImGui::SetWindowFocus("Materials");
        ImGui::EndGroup();break;
    }
}
} // namespace Flux

