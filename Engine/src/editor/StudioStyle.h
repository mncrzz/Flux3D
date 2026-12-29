#pragma once
#include <imgui.h>
#include <algorithm>
#include <cmath>

namespace Flux::Studio {
inline constexpr ImU32 base=IM_COL32(9,9,11,255), glass=IM_COL32(20,20,24,184),
    white=IM_COL32(240,243,248,255),label=IM_COL32(192,197,208,255),
    muted=IM_COL32(155,162,176,255),stroke=IM_COL32(255,255,255,20),accent=IM_COL32(56,189,248,255);
inline ImFont* mono=nullptr;
inline float approach(float from,float to,float speed=19.f){
    const float dt=std::min(.1f,ImGui::GetIO().DeltaTime);
    return std::abs(to-from)<.001f?to:to+(from-to)*std::exp(-speed*dt);
}
inline float ease(ImGuiID id,float target,float initial=0.f,float speed=19.f){
    ImGuiStorage* state=ImGui::GetStateStorage();
    float from=state->GetFloat(id,initial);
    float t=approach(from,target,speed);
    if(t!=from)state->SetFloat(id,t);
    return t;
}
inline ImU32 mix(ImU32 a,ImU32 b,float t){
    auto x=ImGui::ColorConvertU32ToFloat4(a), y=ImGui::ColorConvertU32ToFloat4(b);
    return ImGui::ColorConvertFloat4ToU32({x.x+(y.x-x.x)*t,x.y+(y.y-x.y)*t,x.z+(y.z-x.z)*t,x.w+(y.w-x.w)*t});
}
inline void pushMono(float size=0){
    ImGui::PushFont(mono?mono:ImGui::GetFont(),size);
}
inline void shortcutBadge(ImVec2 p){
    auto* dl=ImGui::GetWindowDrawList();
    dl->AddRectFilled(p,{p.x+38,p.y+20},IM_COL32(255,255,255,12),6);
    dl->AddRect(p,{p.x+38,p.y+20},stroke,6);
    ImVec2 chevron[]={{p.x+7,p.y+11},{p.x+11,p.y+7},{p.x+15,p.y+11}};
    dl->AddPolyline(chevron,3,label,0,1.5f);
    pushMono(14);
    dl->AddText({p.x+21,p.y+10-ImGui::GetFontSize()*.5f},label,"K");
    ImGui::PopFont();
}
} // namespace Flux::Studio
