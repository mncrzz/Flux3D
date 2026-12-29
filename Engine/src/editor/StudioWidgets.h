#pragma once
#include "editor/StudioStyle.h"
#include <imgui.h>
#include <algorithm>
#include <cmath>
#include <string>
#include <string_view>
#include <cstdio>
#include <glm/glm.hpp>

namespace Flux::Studio {
inline std::string toLowerUtf8(const std::string& s) {
    std::string out = s;
    for (size_t i = 0; i < out.size(); ++i) {
        unsigned char c = static_cast<unsigned char>(out[i]);
        if (c >= 'A' && c <= 'Z') {
            out[i] = static_cast<char>(c - 'A' + 'a');
        } else if (i + 1 < out.size() && c == 0xD0) {
            unsigned char c2 = static_cast<unsigned char>(out[i + 1]);
            if (c2 >= 0x90 && c2 <= 0x9F) { // А..П -> а..п
                out[i + 1] = static_cast<char>(c2 + 0x20);
            } else if (c2 >= 0xA0 && c2 <= 0xAF) { // Р..Я -> р..я
                out[i] = static_cast<char>(0xD1);
                out[i + 1] = static_cast<char>(c2 - 0x20);
            } else if (c2 == 0x81) { // Ё -> ё
                out[i] = static_cast<char>(0xD1);
                out[i + 1] = static_cast<char>(0x91);
            }
            i++;
        }
    }
    return out;
}

// Keep search focus in the Inspector child window. Other docks can render
// controls with the same label without stealing a scroll request.
inline void focusProperty(const std::string& group,const std::string& field,float opacity){
    auto* storage=ImGui::GetStateStorage();
    storage->SetFloat(ImGui::GetID("##focusAlpha"),opacity);
    storage->SetBool(ImGui::GetID("##focusSection"),group=="Object");
    if(opacity>0){
        storage->SetInt(ImGui::GetID("##focusGroup"),int(ImGui::GetID(group.c_str())));
        storage->SetInt(ImGui::GetID("##focusField"),int(ImGui::GetID(field.c_str())));
    }
}
inline void seek(const char* label){
    auto* storage=ImGui::GetStateStorage();
    const float focusCountdown=storage->GetFloat(ImGui::GetID("##focusAlpha"));
    if(focusCountdown<=0 || !storage->GetBool(ImGui::GetID("##focusSection")) ||
       storage->GetInt(ImGui::GetID("##focusField"))!=int(ImGui::GetID(label)))return;
    auto p=ImGui::GetCursorScreenPos();
    if(focusCountdown>=.99f)ImGui::SetScrollFromPosY(ImGui::GetCursorPosY()-ImGui::GetScrollY(),.35f);
    ImGui::GetWindowDrawList()->AddRect({p.x,p.y-2},{p.x+ImGui::GetContentRegionAvail().x,p.y+ImGui::GetFrameHeight()+2},
                                          ImGui::GetColorU32(accent,focusCountdown),8);
}
inline void filter(const char* id,const char* hint,ImGuiTextFilter& box,float width){
    ImGui::SetNextItemWidth(width);
    if(ImGui::InputTextWithHint(id,hint,box.InputBuf,sizeof(box.InputBuf),ImGuiInputTextFlags_EscapeClearsAll))
        box.Build();
}
inline bool group(const char* name,bool open=true){
    ImGui::Spacing();
    auto id=ImGui::GetID(name);
    auto* storage=ImGui::GetStateStorage();
    auto focusCountdown=storage->GetFloat(ImGui::GetID("##focusAlpha"));
    bool target=focusCountdown>0 && storage->GetInt(ImGui::GetID("##focusGroup"))==int(id);
    if(focusCountdown>0)storage->SetBool(ImGui::GetID("##focusSection"),target);
    bool expanded=storage->GetBool(id,open);
    auto p=ImGui::GetCursorScreenPos();
    float width=std::max(8.f,ImGui::GetContentRegionAvail().x);
    float h=std::max(32.f,ImGui::GetFrameHeight());
    if(ImGui::InvisibleButton(name,{width,h},ImGuiButtonFlags_EnableNav) || (target && focusCountdown>=.99f)){
        expanded=target && focusCountdown>=.99f?true:!expanded;
        storage->SetBool(id,expanded);
    }
    if(target && focusCountdown>=.99f)ImGui::SetScrollHereY(.2f);
    float hover=ease(id^0xea8u,ImGui::IsItemHovered()?1.f:0.f);
    float t=ease(id^0xb43u,expanded?1.f:0.f,expanded?1.f:0.f,23);
    auto* dl=ImGui::GetWindowDrawList();
    auto b=ImGui::GetItemRectMax();
    dl->AddRectFilled(p,b,ImGui::GetColorU32(mix(IM_COL32(27,28,34,245),IM_COL32(39,44,52,255),hover)),10);
    auto line=mix(stroke,accent,target?focusCountdown:hover*.25f);
    dl->AddRect(p,b,ImGui::GetColorU32(line),10);
    dl->PushClipRect(p,{b.x-24,b.y},true);
    dl->AddText({p.x+12,p.y+(h-ImGui::GetFontSize())*.5f},ImGui::GetColorU32(white),name);
    dl->PopClipRect();
    float x=b.x-16,y=p.y+h*.5f;
    ImVec2 points[]={{x-2-2*t,y-4+2*t},{x+2-2*t,y+2*t},{x-2+6*t,y+4-6*t}};
    dl->AddPolyline(points,3,muted,0,1.5f);
    if(expanded)ImGui::Spacing();
    return expanded;
}
inline void field(const char* name){
    seek(name);
    ImGui::PushID(name);
    float avail=ImGui::GetContentRegionAvail().x;
    float offset=std::min(avail*.42f,ImGui::GetFontSize()*8.f);
    auto p=ImGui::GetCursorScreenPos();
    const float h=ImGui::GetFrameHeight();
    if(avail<180 || ImGui::CalcTextSize(name).x>offset-4){
        ImGui::TextColored(ImGui::ColorConvertU32ToFloat4(label),"%s",name);
    }else{
        ImGui::GetWindowDrawList()->AddText({p.x+4,p.y+(h-ImGui::GetFontSize())*.5f},label,name);
        ImGui::Dummy({offset,h});
        ImGui::SameLine(0,0);
    }
    ImGui::SetNextItemWidth(-1);
}
inline bool toggle(const char* id,bool* value){
    seek(id);
    auto p=ImGui::GetCursorScreenPos();
    auto labelEnd=id;
    while(*labelEnd && !(labelEnd[0]=='#' && labelEnd[1]=='#'))++labelEnd;
    float text=ImGui::CalcTextSize(id,labelEnd).x;
    float w=32+(text>0?text+8:0),h=ImGui::GetFrameHeight();
    bool before=*value;
    bool changed=ImGui::InvisibleButton(id,{w,h},ImGuiButtonFlags_EnableNav);
    if(changed)*value=!*value;
    auto* dl=ImGui::GetWindowDrawList();
    bool hover=ImGui::IsItemHovered();
    bool focus=ImGui::IsItemFocused() && ImGui::GetIO().NavVisible;
    float t=ease(ImGui::GetItemID()^0x391u,*value?1.f:0.f,before?1.f:0.f,25.f);
    float lit=ease(ImGui::GetItemID()^0x392u,hover?1.f:0.f);
    float y=p.y+h*.5f;
    ImVec2 a(p.x,y-9),b(p.x+32,y+9);
    auto track=mix(IM_COL32(53,56,65,255),accent,t);
    dl->AddRectFilled(a,b,ImGui::GetColorU32(mix(track,white,lit*.14f)),9);
    dl->AddRect(a,b,ImGui::GetColorU32(focus?accent:mix(stroke,label,lit*.4f)),9);
    auto knob=mix(white,IM_COL32(7,25,36,255),t);
    dl->AddCircleFilled({p.x+9+14*t,y},6+lit*.5f,ImGui::GetColorU32(knob),24);
    if(text>0)dl->AddText({p.x+40,y-ImGui::GetFontSize()*.5f},ImGui::GetColorU32(label),id,labelEnd);
    if(hover)ImGui::SetMouseCursor(ImGuiMouseCursor_Hand);
    return changed;
}
inline bool flag(const char* name,bool& value){
    field(name);
    if(ImGui::GetContentRegionAvail().x>32)
        ImGui::SetCursorPosX(ImGui::GetCursorPosX()+ImGui::GetContentRegionAvail().x-32);
    bool changed=toggle("##toggle",&value);
    ImGui::PopID();return changed;
}
// The number stays fully legible while the rail moves. Both accept keyboard input.
inline bool slider(const char* name,float& v,float lo,float hi,const char* fmt="%.2f",bool log=false,int* integer=nullptr){
    bool hidden=name[0]=='#' && name[1]=='#';
    if(hidden)ImGui::PushID(name);else field(name);
    const auto flags=ImGuiSliderFlags_AlwaysClamp|(log?ImGuiSliderFlags_Logarithmic:0);
    const float w=hidden?ImGui::CalcItemWidth():ImGui::GetContentRegionAvail().x;
    const float box=std::max(72.f,ImGui::GetFontSize()*4.75f);
    bool changed=false;
    bool hasRail=w>box+48;
    if(hasRail){
        float rail=w-box-8,h=ImGui::GetFrameHeight();
        const auto p=ImGui::GetCursorScreenPos();
        auto* dl=ImGui::GetWindowDrawList();
        bool clicked=ImGui::InvisibleButton("##rail",{rail,h});
        float t=log?std::log(std::max(lo,v)/lo)/std::log(hi/lo):(v-lo)/(hi-lo);
        t=std::clamp(t,0.f,1.f);
        float y=p.y+h*.5f;
        bool active=ImGui::IsItemActive(),hover=ImGui::IsItemHovered();
        if((active || clicked) && ImGui::IsMousePosValid()){
            t=std::clamp((ImGui::GetIO().MousePos.x-p.x-6)/(rail-12),0.f,1.f);
            float next=log?lo*std::pow(hi/lo,t):lo+(hi-lo)*t;
            if(integer){*integer=int(std::round(next));next=float(*integer);}
            changed=v!=next;v=next;
        }
        float progress=ease(ImGui::GetItemID()^0x7a3u,t,t,active?90.f:24.f);
        float light=ease(ImGui::GetItemID()^0x7a4u,active||hover?1.f:0.f);
        float x=p.x+6+(rail-12)*(active?t:progress);
        dl->AddRectFilled({p.x+4,y-1.5f},{p.x+rail-4,y+1.5f},ImGui::GetColorU32(IM_COL32(60,63,74,255)),1.5f);
        dl->AddRectFilled({p.x+4,y-1.5f},{x,y+1.5f},ImGui::GetColorU32(accent),1.5f);
        dl->AddCircleFilled({x,y},4.5f+light,ImGui::GetColorU32(mix(accent,white,light)),24);
        ImGui::SameLine(0,8);
    }
    ImGui::SetNextItemWidth(std::max(32.f,hasRail?box:w));
    float inc=log?std::max(.005f,v*.01f):(hi-lo)*.003f;
    pushMono();
    if(integer)changed|=ImGui::DragInt("##value",integer,1,int(lo),int(hi),fmt,flags);
    else changed|=ImGui::DragFloat("##value",&v,inc,lo,hi,fmt,flags);
    ImGui::PopFont();
    if(ImGui::IsItemHovered(ImGuiHoveredFlags_DelayNormal))
        ImGui::SetTooltip("Drag to adjust or Ctrl+click to type");
    ImGui::PopID();
    return changed;
}
inline bool number(const char* name,float* v,float lo,float hi,const char* format="%.2f",ImGuiSliderFlags flags=0){
    return slider(name,*v,lo,hi,format && *format?format:"%.0f",(flags&ImGuiSliderFlags_Logarithmic)!=0);
}
inline bool whole(const char* name,int* v,int lo,int hi,const char* format="%d"){
    float temp=float(*v);
    return slider(name,temp,float(lo),float(hi),format,false,v);
}
inline bool color(const char* name,glm::vec3& rgb){
    field(name);
    const auto flags=ImGuiColorEditFlags_NoLabel|ImGuiColorEditFlags_DisplayHex|ImGuiColorEditFlags_PickerHueWheel;
    bool changed=ImGui::ColorEdit3("##rgb",&rgb.x,flags);
    ImGui::PopID();
    return changed;
}
} // namespace Flux::Studio
