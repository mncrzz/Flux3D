#include "editor/EditorUI.h"
#include "editor/StudioWidgets.h"
#include "renderer/RenderSystem.h"
#include "renderer/EnvironmentRenderer.h"
#include <imgui.h>
#include <algorithm>
#include <cmath>

namespace Flux {
namespace {
using namespace Studio;
void histogram(RenderSystem& renderer){
    const auto& hist=renderer.histogram((ImGui::GetFrameCount()%4)==0);
    auto* dl=ImGui::GetWindowDrawList();
    const auto p=ImGui::GetCursorScreenPos();
    float width=ImGui::GetContentRegionAvail().x,h=72;
    ImGui::Dummy({width,h});
    if(width<64 || !ImGui::IsItemVisible())return;
    dl->AddRectFilled(p,{p.x+width,p.y+h},IM_COL32(16,16,18,255),8);
    for(int k=1;k<4;k++){
        float x=p.x+(width-16)*(.25f*k)+8;
        dl->AddLine({x,p.y+4},{x,p.y+h-4},stroke);
    }
    const ImU32 channels[]={IM_COL32(237,149,140,214),IM_COL32(144,212,182,214),IM_COL32(128,176,235,214)};
    float top=1.f;
    for(const auto& counts:hist)top=std::max(top,*std::max_element(counts.begin(),counts.end()));
    for(int c=0;c<3;c++){
        ImVec2 curve[64];
        for(int i=0;i<64;i++){
            float x=p.x+8+(width-16)*(i/63.f);
            float y=p.y+h-6-(h-12)*std::sqrt(hist[c][i]/top);
            curve[i]={x,y};
            if(i){
                dl->AddQuadFilled(curve[i-1],curve[i],{x,p.y+h-6},{curve[i-1].x,p.y+h-6},
                                  (channels[c]&0xFFFFFF)|IM_COL32(0,0,0,21));
            }
        }
        dl->AddPolyline(curve,64,channels[c],0,1.5f);
    }
    if(ImGui::IsItemHovered()){
        int i=std::clamp(int(63.f*(ImGui::GetIO().MousePos.x-p.x-8)/(width-16)+.5f),0,63);
        float x=p.x+8+(width-16)*(i/63.f);
        dl->AddLine({x,p.y+4},{x,p.y+h-4},white);
        ImGui::SetTooltip("Output %d to %d    /    128 x 72 samples\nR %.0f     G %.0f     B %.0f",
                          i*4,i*4+3,hist[0][i],hist[1][i],hist[2][i]);
    }
}
void aoControls(RenderSystem& renderer){
    auto& s=renderer.getSettings();
    if(group("Ambient occlusion")){
        bool change=flag("Screen space",s.ssaoEnabled);
        ImGui::BeginDisabled(!s.ssaoEnabled && s.diagnostic!=5);
        slider("Radius",s.ssaoRadius,.05f,1.6f,"%.2f m");
        slider("Strength",s.ssaoIntensity,0.f,2.5f);
        ImGui::EndDisabled();
        if(ImGui::Button(s.diagnostic==5?"Return to lit view":"View occlusion",{-1,0})){
            s.diagnostic=s.diagnostic==5?0:5;change=true;
        }
        if(change)renderer.resetHistory();
    }
}
}
void EditorUI::gradeControls(World&,RenderSystem& renderer){
    using namespace Studio;
    auto& s=renderer.getSettings();
    const bool hall=renderer.getEnvironment()!=nullptr;
    if(group("Exposure")){
        histogram(renderer);
        if(hall){
            flag("Auto exposure",s.autoExposure);
            if(s.autoExposure)slider("Adaptation",s.adaptation,.05f,4.f,"%.2f x",true);
        }
        slider("Exposure",s.exposure,.1f,4.f,"%.2f x",true);
        slider("Bloom",s.bloom,0.f,3.f);
    }
    if(group("Color grading")){
        slider("Contrast",s.contrast,.4f,1.8f);
        slider("Saturation",s.saturation,0.f,2.f);
        color("Balance",s.colorBalance);
        ImGui::PushStyleColor(ImGuiCol_Button,s.compareGrade?IM_COL32(52,68,80,255):IM_COL32(45,45,49,255));
        float half=std::floor((ImGui::GetContentRegionAvail().x-8)*.5f);
        if(ImGui::Button(s.compareGrade?"End split view":"Compare",{half,0})){
            s.compareGrade=!s.compareGrade;s.diagnostic=0;renderer.resetHistory();
        }
        ImGui::PopStyleColor();
        if(ImGui::IsItemHovered())ImGui::SetTooltip("Reference on the left, live settings on the right");
        ImGui::SameLine();
        if(ImGui::Button("Reset grade",{-1,0})){
            s.contrast=s.saturation=1;s.colorBalance=glm::vec3(1);
        }
    }
    if(group("Depth of field")){
        slider("Distance",s.focusDistance,.15f,150.f,"%.2f m",true);
        slider("Lens blur",s.apertureBlur,0,14.f,"%.1f px");
        if(ImGui::Button(pickFocus?"Cancel focus pick":"Pick focus in scene",{-1,0}))pickFocus=!pickFocus;
    }
    if(!hall)aoControls(renderer);
}
void EditorUI::renderEnvironmentInspector(World& world,RenderSystem& renderer){
    using namespace Studio;
    auto& s=renderer.getSettings();
    const auto* env=renderer.getEnvironment();
    const bool sun=selectionType==HierarchySelection::StarLight;
    const bool air=selectionType==HierarchySelection::FogZone;
    ImGui::PushFont(strong,20);
    ImGui::TextUnformatted(sun?"Light & reflections":air?"Air & occlusion":"Camera & lens");
    ImGui::PopFont();
    if(sun){
        ImGui::TextDisabled("Direct light    /    HDR environment");
        if(group("Sun")){
            if(flag("Direct shadows",s.shadowsEnabled))renderer.resetHistory();
            ImGui::BeginDisabled(!s.shadowsEnabled);
            slider("Intensity",s.sunPower,.0f,4.f,"%.2f x");
            color("Tint",s.sunTint);
            ImGui::EndDisabled();
            if(flag("Flashlight",s.flashlight))renderer.resetHistory();
        }
        if(group("Reflections")){
            bool dirty=flag("Planar",s.planarReflections);
            dirty|=flag("Screen space",s.screenReflections);
            ImGui::BeginDisabled(!s.screenReflections);
            slider("Strength",s.reflectStrength,0.f,1.f);
            ImGui::EndDisabled();
            if(dirty)renderer.resetHistory();
        }
        if(group("Scene lights")){
            int n=0;
            for(const auto& o:world.getObjects()){
                if(!o.light.enabled || !world.isGloballyActive(o.id))continue;
                ImGui::PushID(o.id);
                ImGui::ColorButton("##tint",{o.light.color.x,o.light.color.y,o.light.color.z,1},0,{20,20});
                ImGui::SameLine();
                if(ImGui::Selectable(o.name.c_str(),false,0,{0,20}))choose(o.id);
                ImGui::PopID();n++;
            }
            ImGui::TextDisabled("%d of 8 live    /    %u baked",std::min(n,8),env?env->stats().lights:0);
            if(n>8)ImGui::TextWrapped("Only the first eight active lights are rendered");
            if(!n)ImGui::TextWrapped("Add a light from the GameObject menu");
        }
        if(group("Indirect light",false)){
            if(env){
                const auto& h=env->stats();
                ImGui::TextDisabled("%u x %u lightmap",h.atlasWidth,h.atlasHeight);
            }
            ImGui::TextWrapped("Indirect light is baked. Moving geometry updates shadows and reflections.");
        }
    }else if(air){
        ImGui::TextDisabled("Volume    /    Screen space");
        if(group("Volumetric light")){
            flag("Sun shafts",s.volumetricEnabled);
            ImGui::BeginDisabled(!s.volumetricEnabled);
            field("Ray steps");
            Studio::whole("##steps",&s.volumetricSteps,8,96);ImGui::PopID();
            slider("Density",s.fogDensity,0.f,.02f,"%.4f");
            slider("Scattering",s.volumetricIntensity,0.f,1.8f);
            ImGui::EndDisabled();
        }
        aoControls(renderer);
    }else{
        ImGui::TextDisabled("HDR    /    ACES filmic");
        gradeControls(world,renderer);
        if(group("Optics")){
            if(flag("Temporal AA",s.fxaaEnabled))renderer.resetHistory();
            if(flag("Body camera",s.bodyLens))renderer.resetHistory();
            if(s.bodyLens){
                slider("Distortion",s.fisheye,0.f,.52f,"%.3f");
                slider("Shutter",s.shutterMs,0.f,16.f,"%.1f ms");
                slider("Vignette",s.vignetteStrength,0.f,.7f);
                slider("Fringing",s.chromaticAberration,0.f,4.f,"%.2f px");
                slider("Grain",s.filmGrain,0.f,.08f,"%.3f");
            }
        }
    }
}
} // namespace Flux
