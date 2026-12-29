#include "editor/EditorUI.h"
#include "editor/StudioIcons.h"
#include "editor/StudioWidgets.h"
#include "camera.h"
#include <imgui_internal.h>
#include <filesystem>

namespace Flux {
using namespace Studio;
void EditorUI::hierarchyHeading(ProjectManager& project){
    const auto& data=project.getProject();
    auto title=std::filesystem::u8path(data.activeScene).stem().u8string();
    auto* dl=ImGui::GetWindowDrawList();
    auto p=ImGui::GetCursorScreenPos();
    float width=ImGui::GetContentRegionAvail().x;
    ImGui::Dummy({width,48});
    glyph(dl,Mark::Box,{p.x+2,p.y+3},16,accent);
    ImGui::PushFont(strong,18.f);
    ImGui::RenderTextEllipsis(dl,{p.x+28,p.y},{p.x+width,p.y+22},p.x+width,data.name.c_str(),nullptr,nullptr);
    ImGui::PopFont();
    if(history.dirty())title+=" *";
    ImGui::PushFont(uiFont,15.f);
    ImGui::PushStyleColor(ImGuiCol_Text,muted);
    ImGui::RenderTextEllipsis(dl,{p.x+28,p.y+22},{p.x+width,p.y+42},p.x+width,title.c_str(),nullptr,nullptr);
    ImGui::PopStyleColor();
    ImGui::PopFont();
}
void EditorUI::inspectorTabs(){
    int selected=getSelectedObjectId();
    if(selected!=inspected){
        if(selected && deck.tab!=ControlDeck::Pinned && deck.tab!=ControlDeck::Physics)deck.tab=ControlDeck::Scene;
        inspected=selected;
    }
    const char* labels[]={"Scene","Rendering","Physics","Lighting","Debug","Settings","Pinned"};
    const Mark symbols[]={Mark::Box,Mark::Material,Mark::Orbit,Mark::Sun,Mark::Speed,Mark::Tools,Mark::Pin};
    auto* dl=ImGui::GetWindowDrawList();
    float width=ImGui::GetContentRegionAvail().x;
    auto origin=ImGui::GetCursorScreenPos();
    dl->AddRectFilled(origin,{origin.x+width,origin.y+40},IM_COL32(9,9,11,220),12);
    dl->AddRect(origin,{origin.x+width,origin.y+40},stroke,12);
    float slot=(width-8)/7;
    auto active=deck.tab;
    float offset=ease(ImGui::GetID("##tabOffset"),float(active),float(active),27.f);
    float x=origin.x+4+offset*slot;
    dl->AddRectFilled({x,origin.y+4},{x+slot,origin.y+36},IM_COL32(56,189,248,43),9);
    dl->AddRect({x,origin.y+4},{x+slot,origin.y+36},IM_COL32(56,189,248,72),9);
    for(int i=0;i<7;i++){
        ImGui::SetCursorScreenPos({origin.x+4+slot*i,origin.y+4});
        if(ImGui::InvisibleButton(labels[i],{slot,32},ImGuiButtonFlags_EnableNav)){
            deck.tab=i;deck.listening=-1;
        }
        bool hover=ImGui::IsItemHovered() || (ImGui::IsItemFocused() && ImGui::GetIO().NavVisible);
        float t=ease(ImGui::GetItemID()^0x608fu,hover?1.f:0.f);
        if(hover){
            ImGui::SetTooltip("%s",labels[i]);
            ImGui::SetMouseCursor(ImGuiMouseCursor_Hand);
        }
        auto p=ImGui::GetItemRectMin();
        dl->AddRectFilled(p,ImGui::GetItemRectMax(),IM_COL32(255,255,255,int(t*16)),9);
        glyph(dl,symbols[i],{std::round(p.x+slot*.5f-8),p.y+8},16,active==i?accent:mix(muted,white,t));
        if(i==6 && !deck.pins.empty())dl->AddCircleFilled({p.x+slot-7,p.y+7},2,accent,12);
    }
    if(deck.tab!=lastTab){lastTab=deck.tab;tabMix=0;deck.listening=-1;}
    tabMix=approach(tabMix,1.f,22.f);
    ImGui::SetCursorScreenPos({origin.x,origin.y+48});
    ImGui::PushFont(strong,20);
    ImGui::TextUnformatted(labels[deck.tab]);
    ImGui::PopFont();
    ImGui::SameLine(width+ImGui::GetStyle().WindowPadding.x-76);
    auto p=ImGui::GetCursorScreenPos();
    if(ImGui::InvisibleButton("##inspectorSearch",{76,24},ImGuiButtonFlags_EnableNav))showCommands=true;
    glyph(dl,Mark::Search,{p.x+8,p.y+4},16,ImGui::IsItemHovered()?accent:muted);
    shortcutBadge({p.x+38,p.y+2});
    ImGui::SetItemTooltip("Search settings and components");
    ImGui::Dummy({1,1+4*(1-tabMix)});
}
void EditorUI::hudMenu(){
    ImGui::PushFont(strong,16);ImGui::TextUnformatted("Viewport HUD");ImGui::PopFont();
    ImGui::Separator();
    flag("Performance",hud.stats);flag("Render modes",hud.modes);flag("Coordinates & keys",hud.coordinates);
    ImGui::Separator();
    flag("Show during Play",hud.duringPlay);
    flag("Glass blur",glass.enabled);
    if(ImGui::Button("Reset positions",{-1,0}))hud.reset();
    ImGui::TextDisabled("Drag a widget to move it");
}
void EditorUI::toolPalette(World& world,Camera& camera,bool playing){
    paletteBounds={};
    if(playing || viewportSize.x<215 || viewportSize.y<142 || pickFocus || dragSplit)return;
    const auto saved=ImGui::GetCursorScreenPos();
    float height=40.f;
    float button=std::clamp(viewportSize.x*.051f,29.f,36.f);
    float width=button*5+16;
    float bottom=viewportImageMin.y+viewportSize.y-12;
    if(hud.coordinates && viewportSize.x<width+342*uiScale && viewportSize.y>300)bottom-=92*uiScale;
    ImVec2 a(viewportImageMin.x+12,bottom-height),b(a.x+width,bottom);
    paletteBounds={a.x,a.y,b.x,b.y};
    auto* dl=ImGui::GetWindowDrawList();
    float t=ease(ImGui::GetID("##toolsHover"),ImGui::IsMouseHoveringRect(a,b)?1.f:0.f);
    glass.panel(dl,a,b,12,1,t);
    ImGui::PushID("Gizmos");
    const char* labels[]={"Move","Rotate","Scale","Frame selection","Snap"};
    const Mark icons[]={Mark::Move,Mark::Rotate,Mark::Scale,Mark::Focus,Mark::Snap};
    for(int i=0;i<5;i++){
        ImVec2 p(a.x+4+i*button+(i>=3?8.f:0.f),a.y+4);
        ImGui::SetCursorScreenPos(p);
        if(ImGui::InvisibleButton(labels[i],{button,32},ImGuiButtonFlags_EnableNav)){
            if(i<3)gizmoMode=GizmoMode(i);
            else if(i==3)frameObject(world,camera,getSelectedObjectId());
            else snap=!snap;
        }
        bool hover=ImGui::IsItemHovered();
        bool selected=i==int(gizmoMode) || (i==4 && snap);
        float lit=ease(ImGui::GetItemID()^0x630u,hover?1.f:0.f);
        float on=ease(ImGui::GetItemID()^0x605u,selected?1.f:0.f,selected?1.f:0.f);
        dl->AddRectFilled(p,{p.x+button,p.y+32},mix(IM_COL32(255,255,255,int(lit*30)),accent,on),8);
        glyph(dl,icons[i],{std::round(p.x+button*.5f-8),p.y+8},16,mix(white,base,on));
        if(hover){
            ImGui::SetMouseCursor(ImGuiMouseCursor_Hand);
            ImGui::BeginTooltip();
            ImGui::TextUnformatted(labels[i]);ImGui::SameLine(0,12);pushMono();
            ImGui::TextColored(ImGui::ColorConvertU32ToFloat4(accent),"%c",deck.keys[i]);ImGui::PopFont();
            if(i==4)ImGui::TextDisabled("Right-click to change the step");
            ImGui::EndTooltip();
        }
    }
    dl->AddLine({a.x+8+button*3,a.y+10},{a.x+8+button*3,b.y-10},stroke);
    ImGui::SetNextWindowSizeConstraints({236,0},{480,460});
    if(ImGui::BeginPopupContextItem("Snap settings")){
        ImGui::PushFont(strong,17);ImGui::TextUnformatted("Snap increments");ImGui::PopFont();
        flag("Enabled",snap);
        slider("Move",snapMove,.01f,10,"%.2f m",true);
        slider("Rotate",snapRotate,1,90,"%.1f deg");
        slider("Scale",snapScale,.01f,2,"%.2f x",true);
        ImGui::EndPopup();
    }
    ImGui::PopID();
    ImGui::SetCursorScreenPos(saved);ImGui::Dummy({0,0});
}
} // namespace Flux
