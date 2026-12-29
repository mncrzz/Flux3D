#include "editor/ComponentSearch.h"
#include <sstream>
#include "editor/StudioIcons.h"
#include "editor/EditorUI.h"
#include "editor/StudioWidgets.h"
#include "renderer/RenderSystem.h"
#include "renderer/EnvironmentRenderer.h"
#include "scripting/LuaEngine.h"
#include "camera.h"
#include <imgui.h>
#include <imgui_internal.h>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <string>
#include <vector>

namespace Flux {
namespace {
constexpr ImU32 muted=IM_COL32(155,162,176,255),ink=IM_COL32(240,243,248,255),secondary=IM_COL32(186,187,193,255),
    ice=IM_COL32(56,189,248,255),warm=IM_COL32(231,188,121,255),mint=IM_COL32(96,198,154,255);
constexpr ImU32 axisColor[]={IM_COL32(240,110,126,255),IM_COL32(131,207,144,255),IM_COL32(98,172,255,255)};
constexpr int fixed=ImGuiWindowFlags_NoDecoration|ImGuiWindowFlags_NoDocking|
    ImGuiWindowFlags_NoSavedSettings|ImGuiWindowFlags_NoMove|ImGuiWindowFlags_NoNavFocus|
    ImGuiWindowFlags_NoBringToFrontOnFocus|ImGuiWindowFlags_NoScrollWithMouse;
constexpr const char* allWindows[]={"Hierarchy","Scene","Inspector","Models","Materials","Project",
                                     "Console","Performance","Lua","Shaders","API","Shader Graph"};
using Studio::Mark;
using Studio::glyph;
ImVec4 rgba(int r,int g,int b,int a=255){return {r/255.f,g/255.f,b/255.f,a/255.f};}
ImVec4 col(ImU32 c){return ImGui::ColorConvertU32ToFloat4(c);}
void tooltip(const char* s){if(s && ImGui::IsItemHovered(ImGuiHoveredFlags_DelayShort))ImGui::SetTooltip("%s",s);}
bool control(const char* id,Mark icon,const char* label,const char* tip,bool on=false,
             ImU32 tone=ink,float h=29,float width=0,bool strong=false){
    ImVec2 pos=ImGui::GetCursorScreenPos();
    float glyphSize=16.f;
    float text=label?ImGui::CalcTextSize(label).x:0;
    float total=width>0?width:label?glyphSize+text+24:std::max(32.f,h);
    bool fire=ImGui::InvisibleButton(id,{total,h},ImGuiButtonFlags_EnableNav);
    auto* list=ImGui::GetWindowDrawList();
    bool hover=ImGui::IsItemHovered(),held=ImGui::IsItemActive();
    const ImVec2 end(pos.x+total,pos.y+h);
    float hoverMix=Studio::ease(ImGui::GetItemID()^0x21u,hover?1.f:0.f);
    float selectedMix=Studio::ease(ImGui::GetItemID()^0x37u,on?1.f:0.f,on?1.f:0.f);
    auto fill=Studio::mix(IM_COL32(25,27,33,0),IM_COL32(27,49,63,255),selectedMix);
    fill=Studio::mix(fill,IM_COL32(46,57,67,255),held?1.f:hoverMix*.68f);
    if(strong)fill=Studio::mix(ice,IM_COL32(142,219,255,255),hoverMix);
    list->AddRectFilled(pos,end,ImGui::GetColorU32(fill),8);
    bool focus=ImGui::IsItemFocused() && ImGui::GetIO().NavVisible;
    auto edge=Studio::mix(IM_COL32(56,189,248,0),IM_COL32(56,189,248,85),std::max(selectedMix,hoverMix));
    list->AddRect(pos,end,focus?ice:edge,8);
    ImU32 fg=ImGui::GetColorU32(strong?IM_COL32(7,17,23,255):Studio::mix(tone==ink?secondary:tone,ice,selectedMix));
    float left=pos.x+(total-glyphSize-(label?text+8:0))*.5f;
    glyph(list,icon,{std::round(left),std::round(pos.y+(h-glyphSize)*.5f)},glyphSize,fg);
    if(label)list->AddText({left+glyphSize+8,pos.y+(h-ImGui::GetFontSize())*.5f},fg,label);
    tooltip(tip);
    return fire;
}
void lineGap(float h=24.f,float gap=8.f){
    ImGui::SameLine(0,gap);auto p=ImGui::GetCursorScreenPos();
    ImGui::GetWindowDrawList()->AddLine({p.x,p.y+3},{p.x,p.y+h-1},IM_COL32(72,79,92,190));
    ImGui::Dummy({1,h});ImGui::SameLine(0,gap);
}
void section(const char* label){
    ImGui::PushFont(nullptr,15.f);
    ImGui::TextColored(col(muted),"%s",label);
    ImGui::PopFont();
}
} // namespace

void EditorUI::applyStudioTheme(){
    ImGui::StyleColorsDark();
    auto& t=ImGui::GetStyle();
    t.WindowPadding={12,12};t.WindowMinSize={112,64};t.FramePadding={8,6};
    t.ItemSpacing={8,4};t.ItemInnerSpacing={8,4};t.CellPadding={4,4};
    t.WindowBorderSize=1;t.ChildBorderSize=1;t.FrameBorderSize=0;t.PopupBorderSize=1;
    t.FrameRounding=8;t.ChildRounding=12;t.WindowRounding=14;t.PopupRounding=12;
    t.TabRounding=8;t.TabBarBorderSize=0;t.TabBarOverlineSize=0;
    t.TabMinWidthBase=80;t.TabMinWidthShrink=48;
    t.ScrollbarSize=12;t.GrabMinSize=8;t.GrabRounding=4;t.ScrollbarRounding=6;
    ImGui::GetIO().ConfigWindowsResizeFromEdges=true;
    t.IndentSpacing=20;t.DockingSeparatorSize=8;t.WindowMenuButtonPosition=ImGuiDir_Right;
    auto* c=t.Colors;
    const auto deep=rgba(9,9,11),base=rgba(12,12,15),panel=rgba(20,20,24,184),raised=rgba(27,28,34,250);
    const auto hair=rgba(255,255,255,20),hot=rgba(40,42,49),pick=rgba(27,49,62);
    c[ImGuiCol_Text]=col(ink);c[ImGuiCol_TextDisabled]=col(muted);
    c[ImGuiCol_WindowBg]=panel;c[ImGuiCol_ChildBg]=rgba(0,0,0,0);
    c[ImGuiCol_PopupBg]=raised;c[ImGuiCol_MenuBarBg]=base;
    c[ImGuiCol_Border]=hair;c[ImGuiCol_BorderShadow]=rgba(0,0,0,0);
    c[ImGuiCol_FrameBg]=deep;c[ImGuiCol_FrameBgHovered]=hot;c[ImGuiCol_FrameBgActive]=pick;
    c[ImGuiCol_TitleBg]=c[ImGuiCol_TitleBgCollapsed]=rgba(20,20,24);c[ImGuiCol_TitleBgActive]=rgba(20,20,24);
    c[ImGuiCol_ScrollbarBg]=rgba(0,0,0,0);
    c[ImGuiCol_ScrollbarGrab]=rgba(63,63,68);c[ImGuiCol_ScrollbarGrabHovered]=rgba(83,83,89);
    c[ImGuiCol_ScrollbarGrabActive]=col(muted);
    c[ImGuiCol_Button]=rgba(33,34,40);c[ImGuiCol_ButtonHovered]=rgba(45,48,57);
    c[ImGuiCol_ButtonActive]=pick;c[ImGuiCol_Header]=rgba(28,36,45);
    c[ImGuiCol_HeaderHovered]=rgba(37,39,47);c[ImGuiCol_HeaderActive]=pick;
    c[ImGuiCol_CheckMark]=col(ice);c[ImGuiCol_SliderGrab]=col(ice);
    c[ImGuiCol_SliderGrabActive]=col(ice);
    c[ImGuiCol_Separator]=hair;c[ImGuiCol_SeparatorHovered]=col(muted);c[ImGuiCol_SeparatorActive]=col(ice);
    c[ImGuiCol_Tab]=c[ImGuiCol_TabDimmed]=rgba(20,20,24);
    c[ImGuiCol_TabSelected]=rgba(28,48,62);c[ImGuiCol_TabDimmedSelected]=rgba(31,32,39);
    c[ImGuiCol_TabHovered]=hot;c[ImGuiCol_TabSelectedOverline]=col(ice);
    c[ImGuiCol_TabDimmedSelectedOverline]=hair;
    c[ImGuiCol_DockingEmptyBg]=deep;c[ImGuiCol_DockingPreview]=rgba(112,188,245,112);
    c[ImGuiCol_TextSelectedBg]=rgba(103,173,225,96);c[ImGuiCol_DragDropTarget]=col(ice);
    c[ImGuiCol_NavCursor]=col(ice);
    c[ImGuiCol_TableBorderLight]=c[ImGuiCol_TableBorderStrong]=hair;
    c[ImGuiCol_PlotLines]=c[ImGuiCol_PlotHistogram]=col(ice);
    c[ImGuiCol_ModalWindowDimBg]=rgba(9,11,16,152);
}
void EditorUI::notice(const std::string& msg){activeNotice=msg;noticeTime=2.7f;}
void EditorUI::previewPanel(const std::string& name,int id){
    ImGui::GetIO().IniFilename=nullptr; // Never persist QA layouts to the user's workspace
    preview=name;previewObject=id;previewFrames=6;
    if(name=="TestPlay" || name=="TestSelection" || name=="TestMaterial")previewFrames=0;
    if(name=="Lua" || name=="Shaders"){workspaceMode=2;resetDock=true;}
    if(name=="Shader Graph" || name=="Graph"){workspaceMode=3;resetDock=true;preview="Shader Graph";}
}
void EditorUI::menuBrand(){
    ImGui::SetCursorPos({12,0});
    auto p=ImGui::GetCursorScreenPos();
    float d=menuHeight;
    glyph(ImGui::GetWindowDrawList(),Mark::Logo,{p.x+4,p.y+(d-16)*.5f},16,ice);
    ImGui::Dummy({24,ImGui::GetFrameHeight()});ImGui::SameLine(0,2);
    if(ImGui::GetWindowWidth()>920*uiScale){ImGui::PushFont(brandFont,18.f);ImGui::TextColored(col(ink),"Flux3D");ImGui::PopFont();}
    ImGui::SameLine(0,12);
}
void EditorUI::menuWindows(RenderSystem& renderer,ProjectManager& project){
    if(ImGui::BeginMenu("Window")){
        if(ImGui::MenuItem("Search everything","Ctrl+K"))showCommands=true;
        if(ImGui::MenuItem("Maximize Scene","Shift+Space",maxScene))maxScene=!maxScene;
        if(ImGui::BeginMenu("Viewport HUD")){hudMenu();ImGui::EndMenu();}
        ImGui::Separator();
        for(auto name:allWindows){
            if(!renderer.getEnvironment() && (!std::strcmp(name,"Models") || !std::strcmp(name,"Materials")))continue;
            if(ImGui::MenuItem(name)){maxScene=false;ImGui::SetWindowFocus(name);}
        }
        ImGui::Separator();
        if(ImGui::MenuItem("Restore default layout")){resetDock=true;workspaceMode=0;}
        ImGui::EndMenu();
    }
    if(ImGui::BeginMenu("Help")){
        if(ImGui::MenuItem("Quick start")){helpPage=0;showHelp=true;}
        if(ImGui::MenuItem("Keyboard shortcuts")){helpPage=1;showHelp=true;}
        if(ImGui::MenuItem("About Flux3D")){helpPage=2;showHelp=true;}
        ImGui::EndMenu();
    }
    noticeTime=std::max(0.f,noticeTime-ImGui::GetIO().DeltaTime);
    if(noticeTime>0 && !activeNotice.empty()){
        auto* dl=ImGui::GetForegroundDrawList();
        auto size=ImGui::CalcTextSize(activeNotice.c_str());
        auto m=ImGui::GetIO().DisplaySize;
        float w=std::min(size.x+32,m.x-32);
        ImVec2 a((m.x-w)*.5f,m.y-58),b(a.x+w,m.y-20);
        float alpha=std::min(1.f,noticeTime*6);
        dl->AddRectFilled(a,b,ImGui::GetColorU32(IM_COL32(24,27,34,252),alpha),12);
        dl->AddRect(a,b,ImGui::GetColorU32(Studio::stroke,alpha),12);
        dl->PushClipRect(a,b);dl->AddText({a.x+16,a.y+(38-size.y)*.5f},ImGui::GetColorU32(ink,alpha),activeNotice.c_str());dl->PopClipRect();
    }

}
void EditorUI::saveProject(World& world,RenderSystem& renderer,ProjectManager& project,LuaEngine& lua){
    if(project.saveScene(project.getProject().activeScene,world,renderer.getSettings())){
        history.markSaved();
        notice("Scene saved");lua.appendLog("[Project] Saved "+project.getProject().activeScene);
    }else {notice("Save failed");lua.appendLog("[Error] Could not write scene");}
}
void EditorUI::buildDialog(ProjectManager& project){
    buildSettings=project.loadBuildSettings();
    std::snprintf(buildTitleBuf,sizeof(buildTitleBuf),"%s",buildSettings.gameTitle.c_str());
    std::snprintf(buildVersionBuf,sizeof(buildVersionBuf),"%s",buildSettings.version.c_str());
    std::snprintf(buildAuthorBuf,sizeof(buildAuthorBuf),"%s",buildSettings.author.c_str());
    std::snprintf(buildIconBuf,sizeof(buildIconBuf),"%s",buildSettings.iconPath.c_str());
    lastBuildStatus.clear();
    openBuildModal=true;
}

void EditorUI::renderToolbar(World& world,ProjectManager& project,RenderSystem& renderer,LuaEngine& lua,
                             Camera& camera,int width,float top,bool& play){
    float h=std::max(30.f,ImGui::GetFrameHeight());
    bool compact=width<1220*uiScale;
    const float y=(menuHeight-h)*.5f;
    auto next=[y](){ImGui::SameLine(0,4);ImGui::SetCursorPosY(y);};
    if(width>1080*uiScale){
        ImGui::SetCursorPos({ImGui::GetCursorPosX()+16,(menuHeight-h)*.5f});
        ImGui::BeginDisabled(play || !history.canUndo());
        if(control("##undo",Mark::Undo,nullptr,"Undo    Ctrl+Z",false,ink,h))performUndo(world,renderer,lua);
        ImGui::EndDisabled();next();
        ImGui::BeginDisabled(play || !history.canRedo());
        if(control("##redo",Mark::Redo,nullptr,"Redo    Ctrl+Y",false,ink,h))performUndo(world,renderer,lua,true);
        ImGui::EndDisabled();
    }
    float playWidth=compact?44:104*uiScale;
    float startX=std::max(ImGui::GetCursorPosX()+8,(width-playWidth)*.5f);
    ImGui::SetCursorPos({startX,(menuHeight-h)*.5f});
    bool start=control("##simulate",play?Mark::Stop:Mark::Play,compact?nullptr:play?"Stop":"Play",
                       play?"Stop simulation   Ctrl+P":"Play scene    Ctrl+P",false,ink,h,playWidth,true);
    auto playbackButton=[&](int i){
        const auto a=ImGui::GetItemRectMin(),b=ImGui::GetItemRectMax();
        playbackButtons[i]={(a.x+b.x)*.5f,(a.y+b.y)*.5f};
    };
    playbackButton(0);
    auto& io=ImGui::GetIO();
    if(start || (!io.WantTextInput && deck.listening<0 && !ImGui::IsPopupOpen(nullptr,ImGuiPopupFlags_AnyPopupId|ImGuiPopupFlags_AnyPopupLevel) && io.KeyCtrl && ImGui::IsKeyPressed(ImGuiKey_P,false))){
        std::string error,file;
        int line=0;
        if(!play && !scriptEditor.saveAll(lua,renderer))error=scriptEditor.lastError;
        if(!play && error.empty())lua.checkComponents(world.getObjects(),project.getScriptsDir(),error,file,line);
        if(!error.empty()){
            lua.appendLog("[Script Error] "+error);
            notice(error);
            maxScene=false;
            if(!file.empty()){openScriptInEditor(file,project,lua);scriptEditor.reveal(line);}
            else ImGui::SetWindowFocus("Lua");
        }else{
            play=!play;paused=false;stepOnce=false;
            if(play)ImGui::SetWindowFocus("Scene");
        }
    }
    if(play){
        next();if(control("##pause",Mark::Pause,nullptr,"Pause",paused,ink,h))paused=!paused;
        playbackButton(1);
        next();if(control("##step",Mark::Next,nullptr,"Advance one frame",false,ink,h)){paused=true;stepOnce=true;}
        playbackButton(2);
    }
    float right=width-12.f-(compact?104:304*uiScale);
    float left=ImGui::GetItemRectMax().x+12;
    float searchWidth=std::min(288.f*uiScale,right-left-16);
    if(searchWidth>92 && !play){
        ImGui::SetCursorPos({right-searchWidth-16,y});
        auto p=ImGui::GetCursorScreenPos();
        auto* dl=ImGui::GetWindowDrawList();
        if(ImGui::InvisibleButton("##FindControls",{searchWidth,h},ImGuiButtonFlags_EnableNav))showCommands=true;
        float a=Studio::ease(ImGui::GetItemID()^332u,ImGui::IsItemHovered()?1.f:0.f);
        dl->AddRectFilled(p,{p.x+searchWidth,p.y+h},IM_COL32(25,26,32,255),9);
        dl->AddRect(p,{p.x+searchWidth,p.y+h},Studio::mix(Studio::stroke,ice,a*.65f),9);
        glyph(dl,Mark::Search,{p.x+10,p.y+h*.5f-8},16,muted);
        if(searchWidth>=140)dl->AddText({p.x+34,p.y+(h-ImGui::GetFontSize())*.5f},muted,searchWidth>215?"Search everything":"Search");
        Studio::shortcutBadge({p.x+searchWidth-46,p.y+h*.5f-10});
        if(ImGui::IsItemHovered())ImGui::SetMouseCursor(ImGuiMouseCursor_TextInput);
    }
    ImGui::SetCursorPos({std::max(left,right),y});
    ImGui::BeginDisabled(play);
    if(control("##save",Mark::Save,compact?nullptr:"Save","Save scene    Ctrl+S",false,ink,h,compact?32:80*uiScale))
        saveProject(world,renderer,project,lua);
    next();
    if(control("##build",Mark::Build,compact?nullptr:"Build","Open build settings",false,ink,h,compact?32:88*uiScale))
        buildDialog(project);
    ImGui::EndDisabled();
    next();
    if(control("##layouts",Mark::Layout,compact?nullptr:"Workspace","Arrange panels and scale the editor",false,
               ink,h,compact?32:128*uiScale))ImGui::OpenPopup("Layouts");
    ImGui::SetNextWindowSizeConstraints({250,0},{480,700});
    if(ImGui::BeginPopup("Layouts")){
        section("Layout");
        const char* presets[]={"Scene editing","Lighting","Scripting","Shader Graph"};
        for(unsigned i=0;i<IM_ARRAYSIZE(presets);i++)if(ImGui::MenuItem(presets[i],nullptr,workspaceMode==i)){
            workspaceMode=i;resetDock=true;maxScene=false;
        }
        ImGui::Separator();
        ImGui::SetNextItemWidth(155);
        Studio::number("UI scale",&uiScale,.8f,1.35f,"%.2fx");
        if(ImGui::MenuItem("Restore defaults")){uiScale=1;resetDock=true;workspaceMode=0;maxScene=false;}
        ImGui::EndPopup();
    }
}

void EditorUI::workspace(World& world,RenderSystem& renderer,LuaEngine& lua,ProjectManager& project,
                         Camera& camera,int w,int h,bool& play){
    auto& io=ImGui::GetIO();
    if(!ImGui::GetActiveID())history.finish();
    if(pickFocus && (play || ImGui::IsKeyPressed(ImGuiKey_Escape,false) ||
        selectionType!=HierarchySelection::Atmosphere))pickFocus=false;
    if(play)dragSplit=false;
    const auto& measuredFrame=renderer.statistics();
    if(!profileHold && measuredFrame.id>measured && measuredFrame.frame>0.f){
        measured=measuredFrame.id;
        profileSample=measuredFrame;
        frameTimes[sampleIndex]=measuredFrame.frame;
        gpuTimes[sampleIndex]=measuredFrame.gpuValid?measuredFrame.total.gpu:0.f;
        sampleIndex=(sampleIndex+1)%int(frameTimes.size());
        validSamples=std::min(int(frameTimes.size()),validSamples+1);
    }
    const auto& data=project.getProject();
    auto key=data.rootDir+"\n"+data.activeScene;
    if(!play && sceneKey!=key){
        history.clear();sceneKey=key;draggingAxis=-1;dragEdit.reset();pendingFocus=false;
    }
    if(!play){paused=stepOnce=false;}
    if(pendingFocus){
        if(ImGui::IsMouseDown(1) || play)pendingFocus=false;
        else{
            camera.Position=glm::mix(camera.Position,focusTarget,1.f-std::exp(-io.DeltaTime*18.f));
            if(glm::distance(focusTarget,camera.Position)<.008f){
                camera.Position=focusTarget;
                pendingFocus=false;
            }
        }
    }
    const float y=menuHeight+6.f;
    float pad=maxScene?0.f:8.f;
    const float space=std::max(100.f,h-y-pad);
    const float dockWidth=w-pad*2;
    ImGui::GetBackgroundDrawList()->AddRectFilled({0,0},{float(w),float(h)},Studio::base);
    ImGui::SetNextWindowPos({pad,y});
    ImGui::SetNextWindowSize({dockWidth,space});
    ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding,{0,0});
    ImGui::PushStyleVar(ImGuiStyleVar_WindowRounding,0);
    ImGui::PushStyleVar(ImGuiStyleVar_WindowBorderSize,0);
    ImGui::PushStyleColor(ImGuiCol_WindowBg,rgba(9,9,11));
    ImGui::Begin("##StudioDockspace",nullptr,fixed);
    ImGui::PopStyleColor();
    ImGui::PopStyleVar(3);
    const auto root=ImGui::GetID("StudioDock.v1");
    if(resetDock || !ImGui::DockBuilderGetNode(root)){
        resetDock=false;
        ImGui::DockBuilderRemoveNode(root);
        ImGui::DockBuilderAddNode(root,ImGuiDockNodeFlags_DockSpace);
        ImGui::DockBuilderSetNodeSize(root,{dockWidth,space});
        ImGuiID main=root,left=0,right=0,base=0;
        float rw=std::clamp(dockWidth*(workspaceMode==1?.258f:.232f),std::min(dockWidth*.28f,348.f),440.f);
        float lw=std::clamp(w*.159f,std::min(w*.22f,240.f),280.f*std::max(1.f,uiScale));
        float bh=std::clamp(space*(workspaceMode==3?.525f:workspaceMode==2?.468f:workspaceMode==1?.23f:.299f),
                            std::min(space*.367f,211.f),workspaceMode>=2?600.f:365.f);
        ImGui::DockBuilderSplitNode(main,ImGuiDir_Right,rw/dockWidth,&right,&main);
        ImGui::DockBuilderSplitNode(main,ImGuiDir_Down,bh/space,&base,&main);
        ImGui::DockBuilderSplitNode(main,ImGuiDir_Left,lw/(dockWidth-rw),&left,&main);
        ImGui::DockBuilderDockWindow("Scene",main);
        ImGui::DockBuilderDockWindow("Hierarchy",left);
        ImGui::DockBuilderDockWindow("Inspector",right);
        if(workspaceMode==2)ImGui::DockBuilderDockWindow("Lua",base);
        if(workspaceMode==3)ImGui::DockBuilderDockWindow("Shader Graph",base);
        if(renderer.getEnvironment())ImGui::DockBuilderDockWindow(workspaceMode==1?"Materials":"Models",base);
        for(int i=3;i<IM_ARRAYSIZE(allWindows);i++){
            if(workspaceMode==3 && i==11)continue;
            if(!renderer.getEnvironment() && (i==3||i==4))continue;
            if((workspaceMode==2 && i==8) || (workspaceMode==1 && i==4) || (workspaceMode!=1 && i==3))continue;
            ImGui::DockBuilderDockWindow(allWindows[i],base);
        }
        ImGui::DockBuilderFinish(root);
        pendingLayout=2;
    }
    ImGui::PushStyleColor(ImGuiCol_Separator,Studio::base);
    ImGui::DockSpace(root,{0,0},maxScene?ImGuiDockNodeFlags_KeepAliveOnly:ImGuiDockNodeFlags_None);
    ImGui::PopStyleColor();
    ImGui::End();
    if(maxScene){deck.listening=-1;}
    if(maxScene)renderSceneViewport(world,renderer,camera,0,y,float(w),space,play);
    else{
        const auto revision=history.serial();
        History::Appearance before(world,renderer.getSettings());
        renderHierarchy(world,project,lua,camera,renderer,y,space);
        renderSceneViewport(world,renderer,camera,0,0,0,0,play);
        auto* selection=world.findById(getSelectedObjectId());
        std::optional<History::Properties> props;
        if(!play && selection)props.emplace(*selection);
        renderInspector(world,renderer,lua,project,camera);
        if(!play && history.serial()==revision){
            auto* after=props?world.findById(props->id):nullptr;
            if(after && props->changed(*after))history.edit(std::move(*props),ImGui::GetActiveID());
            else if(before.changed(world,renderer.getSettings()))history.edit(std::move(before),ImGui::GetActiveID());
        }
        renderBottomDock(renderer,lua,project,world,camera,0,0,0,0);
        if(pendingLayout){
            --pendingLayout;
            ImGui::SetWindowFocus(workspaceMode==3?"Shader Graph":workspaceMode==2?"Lua":!renderer.getEnvironment()?"Project":
                                 workspaceMode==1?"Materials":"Models");
            ImGui::SetWindowFocus("Scene");
        }
    }
    if(previewFrames && --previewFrames==0){
        auto& s=renderer.getSettings();
        if(previewObject>0)choose(previewObject);
        if(preview=="Lighting"){selectionType=HierarchySelection::StarLight;deck.tab=3;}
        else if(preview=="Rendering")deck.tab=1;
        else if(preview=="Physics")deck.tab=2;
        else if(preview=="Debug")deck.tab=4;
        else if(preview=="Settings")deck.tab=5;
        else if(preview=="Pinned")deck.tab=6;
        else if(preview=="HUD"){hud.stats=hud.modes=hud.coordinates=true;}
        else if(preview=="NoHUD"){hud.stats=hud.modes=hud.coordinates=false;glass.enabled=false;}
        else if(preview=="NoBlur"){hud.stats=hud.modes=hud.coordinates=true;glass.enabled=false;}
        else if(preview=="Studio")selectionType=HierarchySelection::Atmosphere;
        else if(preview=="AO"){selectionType=HierarchySelection::FogZone;s.diagnostic=5;}
        else if(preview=="Compare"){s.compareGrade=true;s.saturation=.52f;s.contrast=1.14f;}
        else if(preview=="DOF"){s.focusDistance=2.f;s.apertureBlur=11.f;}
        else if(preview=="Max")maxScene=true;
        else if(preview=="SSR"){hud.stats=true;s.screenReflections=true;selectionType=HierarchySelection::StarLight;}
        else if(preview=="Commands")showCommands=true;
        else if(preview=="Build")buildDialog(project);
        else if(preview=="Parts"){allParts=true;ImGui::SetWindowFocus("Models");}
        else if(preview=="Guide" || preview=="About"){helpPage=preview=="Guide"?0:2;showHelp=true;}
        else if(preview=="Normals")s.diagnostic=2;
        else if(preview=="Depth")s.diagnostic=4;
        else if(preview=="Roughness")s.diagnostic=3;
        else if(preview=="Base")s.diagnostic=1;
        else if(!preview.empty())ImGui::SetWindowFocus(preview.c_str());
        renderer.resetHistory();
    }
    commands(world,renderer,lua,project,camera,play);
}

void EditorUI::frameObject(World& world,Camera& cam,int id){
    auto* entry=world.findById(id);
    if(!entry){notice("Select a scene object to frame");return;}
    auto xf=world.getWorldMatrix(id);
    float size=std::max({glm::length(glm::vec3(xf[0])),glm::length(glm::vec3(xf[1])),glm::length(glm::vec3(xf[2]))});
    glm::vec3 center=world.getWorldPosition(id);
    float d=std::clamp(size*1.52f/std::tan(glm::radians(std::max(25.f,cam.Zoom))*.5f),1.2f,58.f);
    focusTarget=center-d*cam.Front;
    pendingFocus=true;
}

void EditorUI::viewportTools(RenderSystem& renderer,Camera& cam,bool playing){
    auto& s=renderer.getSettings();
    float width=ImGui::GetContentRegionAvail().x;
    float height=std::max(24.f,ImGui::GetFrameHeight()-4);
    ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding,{8,6});
    ImGui::PushStyleVar(ImGuiStyleVar_ItemSpacing,{4,4});
    ImGui::SetCursorPosX(ImGui::GetCursorPosX()+8);ImGui::SetCursorPosY(ImGui::GetCursorPosY()+4);
    if(control("##view",Mark::Camera,width>530?playing?"Game":"Perspective":nullptr,
               "Camera and field of view",false,ink,height))ImGui::OpenPopup("CameraOptions");
    ImGui::SetNextWindowSizeConstraints({280,0},{512,800});
    if(ImGui::BeginPopup("CameraOptions")){
        ImGui::SetNextItemWidth(133);
        Studio::number("Field of view",&cam.Zoom,24.f,105.f,"%.1f deg");
        ImGui::SetNextItemWidth(133);
        Studio::number("Fly speed",&cam.MovementSpeed,.7f,25.f,"%.1f m/s");
        if(currentProject && !playing){
            ImGui::SeparatorText("Saved views");
            auto views=currentProject->sceneViews();
            int makeFirst=-1,remove=-1;
            for(int i=0;i<int(views.size());i++){
                ImGui::PushID(i);
                if(ImGui::Selectable(views[i].name.c_str(),false,0,{194,24})){
                    pendingFocus=false;
                    views[i].apply(cam);renderer.resetHistory();
                }
                if(ImGui::BeginPopupContextItem("View options")){
                    if(ImGui::MenuItem("Use on open",nullptr,false,i!=0))makeFirst=i;
                    if(ImGui::MenuItem("Remove view"))remove=i;
                    ImGui::EndPopup();
                }
                if(i==0){ImGui::SameLine();ImGui::TextDisabled("Home");}
                ImGui::PopID();
            }
            if(!views.empty())ImGui::Separator();
            ImGui::SetNextItemWidth(178);
            bool enter=ImGui::InputTextWithHint("##viewname","Save current view",savedViewName,sizeof(savedViewName),ImGuiInputTextFlags_EnterReturnsTrue);
            ImGui::SameLine();
            bool available=savedViewName[0] && views.size()<48 &&
                std::none_of(views.begin(),views.end(),[&](const auto& view){return view.name==savedViewName;});
            ImGui::BeginDisabled(!available);
            bool save=(ImGui::Button("Save") || enter) && available;
            ImGui::EndDisabled();
            if(save || makeFirst>=0 || remove>=0){
                if(save)views.push_back({savedViewName,cam.Position,cam.Yaw,cam.Pitch,cam.Zoom});
                if(remove>=0)views.erase(views.begin()+remove);
                if(makeFirst>0)std::rotate(views.begin(),views.begin()+makeFirst,views.begin()+makeFirst+1);
                if(currentProject->saveViews(views)){savedViewName[0]=0;notice("Saved views updated");}
                else notice("Could not save this view");
            }
        }
        ImGui::EndPopup();
    }
    if(width>345){
        lineGap(height,4);
        if(control("##lighting",Mark::Sun,width>665?"Lighting":nullptr,"Light and reflections",false,ink,height)){
            deck.tab=3;selectionType=HierarchySelection::StarLight;ImGui::SetWindowFocus("Inspector");
        }
        ImGui::SameLine();
        if(control("##grid",Mark::Grid,nullptr,"Floor grid",s.showEditorGrid,ink,height))s.showEditorGrid=!s.showEditorGrid;
        ImGui::SameLine();
        if(control("##lens",Mark::Orbit,nullptr,"Camera lens",s.bodyLens&&renderer.getEnvironment(),ink,height)){
            if(renderer.getEnvironment()){s.bodyLens=!s.bodyLens;renderer.resetHistory();}
            else{deck.tab=0;selectionType=HierarchySelection::Atmosphere;ImGui::SetWindowFocus("Inspector");}
        }
        ImGui::SameLine();
        if(control("##aa",Mark::Eye,width>670?(renderer.getEnvironment()?"TAA":"FXAA"):nullptr,"Anti-aliasing",s.fxaaEnabled,ink,height)){
            s.fxaaEnabled=!s.fxaaEnabled;renderer.resetHistory();
        }
        if(!playing && width>432*uiScale){
            static const char* views[]={"Lit","Base color","Normals","Roughness","Depth","Occlusion"};
            ImGui::SameLine(0,8);
            ImGui::SetNextItemWidth(width>670*uiScale?120*uiScale:84*uiScale);
            ImGui::PushStyleVar(ImGuiStyleVar_FramePadding,{8,(height-ImGui::GetFontSize())*.5f});
            if(ImGui::BeginCombo("##Mode",views[std::clamp(s.diagnostic,0,5)])){
                for(int i=0;i<6;i++)if(ImGui::Selectable(views[i],s.diagnostic==i)){
                    s.diagnostic=i;renderer.resetHistory();
                }
                ImGui::EndCombo();
            }
            ImGui::PopStyleVar();
        }
    }
    if(width>206){
        float right=width-(width>575?128:76);
        ImGui::SameLine(std::max(right,ImGui::GetItemRectMax().x-ImGui::GetWindowPos().x+2));
        if(control("##metrics",Mark::Speed,width>575?"HUD":nullptr,"Configure overlay",(!playing || hud.duringPlay) && (hud.stats||hud.modes||hud.coordinates),ink,height))
            ImGui::OpenPopup("##HUD");
        ImGui::SetNextWindowSizeConstraints({248,0},{400,560});
        if(ImGui::BeginPopup("##HUD")){hudMenu();ImGui::EndPopup();}
    }
    ImGui::SameLine(std::max(width-40,ImGui::GetItemRectMax().x-ImGui::GetWindowPos().x+2));
    if(control("##max",maxScene?Mark::Minimize:Mark::Maximize,nullptr,"Maximize    Shift+Space",false,ink,height))maxScene=!maxScene;
    ImGui::PopStyleVar(2);
}
void EditorUI::viewportOverlay(World& world,Camera& cam,RenderSystem& renderer,bool playing){
    char keys[86];
    std::snprintf(keys,sizeof(keys),"%c Move   %c Rotate   %c Scale   %c Focus",deck.keys[0],deck.keys[1],deck.keys[2],deck.keys[3]);
    int id=getSelectedObjectId();
    auto* selected=world.findById(id);
    glm::vec3 position=selected?world.getWorldPosition(id):glm::vec3(0);
    glass.origin=viewportImageMin;glass.extent=glm::vec2(viewportSize);
    hud.draw(glass,renderer.statistics(),renderer.getSettings(),renderer.getEnvironment()!=nullptr,
             viewportImageMin,viewportSize,cam.Position,selected && !playing?&position:nullptr,playing,
             playing?"WASD Move   Tab Cursor   Esc Stop":keys);
    toolPalette(world,cam,playing);
    if(playing)return;
    ImVec2 min(viewportImageMin.x,viewportImageMin.y);
    auto* dl=ImGui::GetWindowDrawList();
    float right=min.x+viewportSize.x;
    auto& fx=renderer.getSettings();
    auto caption=[&](const char* text,float x,float y){
        float w=ImGui::CalcTextSize(text).x+24;
        x=std::max(min.x+4,std::min(right-w-4,x));
        dl->AddRectFilled({x,y},{x+w,y+ImGui::GetFontSize()+12},IM_COL32(16,16,19,224),6);
        dl->AddText({x+12,y+6},ink,text);
    };
    if(fx.compareGrade && !fx.diagnostic){
        float x=std::round(min.x+viewportSize.x*fx.comparisonSplit),b=min.y+viewportSize.y;
        float y=min.y+viewportSize.y*.5f;
        dl->AddLine({x-1,min.y},{x-1,b},IM_COL32(10,10,10,180));
        dl->AddLine({x,min.y},{x,b},ink,1.5f);
        dl->AddRectFilled({x-6,y-16},{x+6,y+16},dragSplit?ice:ink,6);
        for(int i:{-2,2})dl->AddLine({x+i,y-6},{x+i,y+6},IM_COL32(17,17,19,255));
        if(x-min.x>120)caption("Reference",x-40-ImGui::CalcTextSize("Reference").x,b-48);
        if(right-x>120)caption("Graded",x+16,b-48);
    }
    if(pickFocus)caption("Click a surface to focus    /    Esc to cancel",min.x+16,min.y+viewportSize.y-48);
    const auto center=ImVec2(right-51,min.y+52);
    if(viewportSize.x>260 && viewportSize.y>180){
        dl->AddCircleFilled(center,37.f,IM_COL32(18,21,28,133),48);
        std::array<int,3> axes{0,1,2};
        std::sort(axes.begin(),axes.end(),[&](int a,int b){return cam.Front[a]>cam.Front[b];});
        for(int i:axes){
            ImVec2 endpoint(center.x+cam.Right[i]*25,center.y-cam.Up[i]*25);
            dl->AddLine(center,endpoint,axisColor[i],2);
            dl->AddCircleFilled(endpoint,7.8f,axisColor[i],24);
            char label[]={char('X'+i),0};
            dl->AddText(ImGui::GetFont(),13,{endpoint.x-3.8f,endpoint.y-7.5f},IM_COL32(11,14,20,255),label);
        }
    }

}
void EditorUI::panelsEnvironment(World& world,RenderSystem& renderer,Camera& cam){
    bool room=renderer.getEnvironment()!=nullptr;
    ImGui::Spacing();section("Environment");
    auto row=[&](Mark icon,const char* text,HierarchySelection kind){
        auto start=ImGui::GetCursorScreenPos();
        bool selected=selectionType==kind;
        float h=std::max(28.f,ImGui::GetFrameHeight());
        ImGui::PushID(int(kind));
        if(ImGui::Selectable("##category",selected,0,{0,h})){
            deck.tab=0;selectionType=kind;pickFocus=false;ImGui::SetWindowFocus("Inspector");
        }
        auto* dl=ImGui::GetWindowDrawList();
        glyph(dl,icon,{start.x+4,start.y+(h-16)*.5f},16,selected?ink:secondary);
        dl->AddText({start.x+28,start.y+(h-ImGui::GetFontSize())*.5f},selected?ink:secondary,text);
        if(selected)dl->AddRectFilled({start.x-4,start.y+4},{start.x-2,start.y+h-4},ice,1);
        ImGui::PopID();
    };
    row(Mark::Sun,room?"Light & reflections":"Sun & shadows",HierarchySelection::StarLight);
    row(Mark::Fog,room?"Air & occlusion":"Volumetric fog",HierarchySelection::FogZone);
    row(Mark::Camera,room?"Camera & lens":"Sky & camera",HierarchySelection::Atmosphere);
    ImGui::Spacing();ImGui::Separator();ImGui::Spacing();
    char count[64];std::snprintf(count,sizeof(count),"Scene    %zu",world.getObjects().size());
    section(count);
}
void EditorUI::folderIcon(const SceneObject& item,int children){
    ImVec2 a=ImGui::GetItemRectMin();
    auto* dl=ImGui::GetWindowDrawList();
    const float h=ImGui::GetItemRectSize().y;
    auto icon=children?Mark::Folder:item.light.enabled?Mark::Light:item.camera.enabled?Mark::Camera:
        item.script.enabled?Mark::Code:Mark::Box;
    ImU32 color=children?secondary:muted;
    if(!item.active)color=IM_COL32(94,103,116,255);
    glyph(dl,icon,{a.x+ImGui::GetFontSize()+ImGui::GetStyle().FramePadding.x,a.y+h*.5f-8},16,color);
    if(children){
        char value[24];std::snprintf(value,sizeof(value),"%d",children);
        float x=ImGui::GetItemRectMax().x-ImGui::CalcTextSize(value).x-2;
        if(x>a.x+47+ImGui::CalcTextSize(item.name.c_str()).x)
            dl->AddText(codeFont?codeFont:ImGui::GetFont(),14*uiScale,{x,a.y+(h-14*uiScale)*.5f},muted,value);
    }
}

void EditorUI::renderTransform(World& w,SceneObject& item){
    bool open=Studio::group("Transform");
    if(!open)return;
    const auto row=[&](const char* label,glm::vec3 initial,float unit,float reset,auto commit){
        ImGui::PushID(label);
        ImGui::TableNextRow();ImGui::TableNextColumn();
        Studio::seek(label);
        ImGui::AlignTextToFramePadding();ImGui::TextUnformatted(label);
        auto value=initial;
        for(int i=0;i<3;i++){
            ImGui::TableNextColumn();ImGui::PushID(i);
            ImGui::SetNextItemWidth(-1);
            auto min=ImGui::GetCursorScreenPos();
            ImGui::PushStyleVar(ImGuiStyleVar_FramePadding,{5,5});
            Studio::pushMono();
            ImGui::DragFloat("##axis",&value[i],unit,0,0,"%.3f",ImGuiSliderFlags_NoRoundToFormat);
            ImGui::PopFont();
            ImGui::PopStyleVar();
            auto max=ImGui::GetItemRectMax();
            ImGui::GetWindowDrawList()->AddLine({min.x+1,min.y+4},{min.x+1,max.y-4},axisColor[i],2);
            if(ImGui::IsItemHovered()){
                ImGui::SetTooltip("%s %c     Ctrl + click to type",label,'X'+i);
            }
            if(ImGui::BeginPopupContextItem("Reset value")){
                if(ImGui::MenuItem("Reset axis"))value[i]=reset;
                if(ImGui::MenuItem("Reset vector"))value=glm::vec3(reset);
                ImGui::EndPopup();
            }
            ImGui::PopID();
        }
        if(value!=initial && std::isfinite(glm::dot(value,value)))commit(value);
        ImGui::PopID();
    };
    if(ImGui::BeginTable("Coordinates",4,ImGuiTableFlags_SizingStretchSame|ImGuiTableFlags_NoPadOuterX)){
        ImGui::TableSetupColumn("Property",ImGuiTableColumnFlags_WidthFixed,63*uiScale);
        for(auto name:{"X","Y","Z"})ImGui::TableSetupColumn(name,ImGuiTableColumnFlags_WidthStretch);
        row("Position",item.position,.019f,0,[&](auto v){w.setObjectPosition(&item,v);});
        row("Rotation",item.rotation,.5f,0,[&](auto v){w.setObjectRotation(&item,v);});
        row("Scale",item.scale,.01f,1,[&](auto v){
            w.setObjectScale(&item,glm::clamp(v,glm::vec3(.01f),glm::vec3(500.f)));
        });
        ImGui::EndTable();
    }
}

void EditorUI::commands(World& world,RenderSystem& renderer,LuaEngine& lua,ProjectManager& project,Camera& cam,bool& play){
    if(showCommands){
        deck.listening=-1;
        commandIndex=0;
        commandSearch[0]=0;
        showCommands=false;
        ImGui::OpenPopup("##Commands");
    }
    const auto screen=ImGui::GetIO().DisplaySize;
    ImGui::SetNextWindowPos({screen.x*.5f,screen.y*.15f},ImGuiCond_Appearing,{.5f,0});
    ImGui::SetNextWindowSize({std::min(screen.x-48,600.f*uiScale),0},ImGuiCond_Always);
    ImGui::SetNextWindowBgAlpha(.06f);
    if(!ImGui::BeginPopup("##Commands",ImGuiWindowFlags_NoTitleBar|ImGuiWindowFlags_NoDocking))return;
    auto p=ImGui::GetWindowPos(),size=ImGui::GetWindowSize();
    auto* dl=ImGui::GetWindowDrawList();
    dl->PushClipRectFullScreen();
    glass.panel(dl,p,{p.x+size.x,p.y+size.y},12);
    dl->PopClipRect();
    bool opened=ImGui::IsWindowAppearing();
    if(opened)ImGui::SetKeyboardFocusHere();
    ImGui::SetNextItemWidth(-1);
    bool changed=ImGui::InputTextWithHint("##Find","Search settings, components, objects and commands",commandSearch,sizeof(commandSearch));
    // Build the index only on open. Keep object ids, never references across an undo.
    if(opened){
        actions.clear();
        auto add=[&](std::string title,int kind,int id=0,std::string hint={},std::string control={},
                     std::string group={},std::string field={}){
            auto filter=Studio::toLowerUtf8(title+" "+control);
            actions.push_back({std::move(title),std::move(hint),std::move(filter),std::move(control),
                               std::move(group),std::move(field),kind,id});
        };
        add("Frame selection",0,0,deck.keys.substr(3,1));
        add("Maximize Scene",1,0,"Shift + Space");
        add("Toggle grid",2,0,deck.keys.substr(5,1));
        add("Toggle snapping",3,0,deck.keys.substr(4,1));
        if(!play){add("Save scene",4,0,"Ctrl + S");add("Build project",5);}
        add("Default workspace",6);add("Camera and lens",7);add("Lighting",8);
        if(!play){add("Create a point light",9);add("Create a cube",10);}
        for(const auto& script:project.listAssets("Scripts"))
            if(std::filesystem::u8path(script).extension()==".lua")add("Edit "+script,16,0,"Lua",script);
        for(int i=0;i<IM_ARRAYSIZE(allWindows);i++){
            if((i==3||i==4) && !renderer.getEnvironment())continue;
            add(std::string("Open ")+allWindows[i],11,i);
        }
        constexpr const char* tabs[]={"Scene","Rendering","Physics","Lighting","Debug","Settings","Pinned"};
        for(int i=0;i<IM_ARRAYSIZE(tabs);i++)add(std::string("Inspector / ")+tabs[i],15,i);
        auto* selection=world.findById(getSelectedObjectId());
        const auto* env=renderer.getEnvironment();
        for(const auto& row:deck.catalog(env!=nullptr,selection))
            add(row.first,13,0,deck.pins.count(row.second)?"Pinned":"Setting",row.second);
        auto component=[&](const SceneObject& item){
            Studio::componentSearch(item,[&](const char* group,const char* field){
                std::string title=item.name+" / "+group;
                if(*field)title+=std::string(" / ")+field;
                add(title,14,item.id,"Component",{},group,field);
            },env?&env->library():nullptr);
        };
        if(selection)component(*selection);
        for(const auto& item:world.getObjects())add(item.name,12,item.id,"Scene");
        for(const auto& item:world.getObjects()){
            if(&item==selection)continue;
            // Keep the factory's many static parts searchable without duplicating
            // identical component strings for every instance.
            if(item.mesh.shape==ObjectShape::SetPiece){
                add(item.name+" / PBR mesh",14,item.id,"Component",{},"PBR mesh");
                add(item.name+" / Transform",14,item.id,"Component",{},"Transform");
            }else component(item);
        }
    }
    if(opened || changed){
        commandIndex=0;filtered.clear();
        std::istringstream query(Studio::toLowerUtf8(commandSearch));
        std::vector<std::string> terms;
        for(std::string word;query>>word;)terms.push_back(word);
        for(size_t i=0;i<actions.size();i++){
            const auto& text=actions[i].filter;
            if(std::all_of(terms.begin(),terms.end(),[&](const auto& word){return text.find(word)!=std::string::npos;}))
                filtered.push_back(i);
        }
    }
    ImGui::Spacing();
    if(ImGui::IsKeyPressed(ImGuiKey_UpArrow) && commandIndex)--commandIndex;
    if(ImGui::IsKeyPressed(ImGuiKey_DownArrow))++commandIndex;
    commandIndex=std::min(commandIndex,filtered.empty()?0u:unsigned(filtered.size()-1));
    int pick=ImGui::IsKeyPressed(ImGuiKey_Enter) && !filtered.empty()?int(commandIndex):-1;
    ImGui::BeginChild("Results",{0,std::min(screen.y*.48f,10.f*ImGui::GetFrameHeight())});
    if(filtered.empty())ImGui::TextDisabled("No matches");
    bool move=opened || changed || ImGui::IsKeyPressed(ImGuiKey_UpArrow) || ImGui::IsKeyPressed(ImGuiKey_DownArrow);
    ImGuiListClipper clip;
    clip.Begin(int(filtered.size()));
    if(move && !filtered.empty())clip.IncludeItemByIndex(int(commandIndex));
    while(clip.Step())for(int i=clip.DisplayStart;i<clip.DisplayEnd;i++){
        const auto& m=actions[filtered[i]];
        ImGui::PushID(i);
        auto a=ImGui::GetCursorScreenPos();
        auto width=ImGui::GetContentRegionAvail().x;
        auto height=ImGui::GetFrameHeight();
        if(ImGui::Selectable("##result",commandIndex==i,ImGuiSelectableFlags_NoAutoClosePopups,{width,height}))pick=i;
        if(commandIndex==i && move)ImGui::SetScrollHereY(.45f);
        auto* list=ImGui::GetWindowDrawList();
        glyph(list,m.kind==13?Mark::Tools:m.kind==14?Mark::Box:m.kind==12?Mark::Folder:Mark::Code,
              {a.x+6,a.y+(height-16)*.5f},16,commandIndex==i?ice:secondary);
        float right=a.x+width-10,y=a.y+(height-ImGui::GetFontSize())*.5f;
        if(!m.hint.empty()){
            Studio::pushMono(14);
            right-=ImGui::CalcTextSize(m.hint.c_str()).x;
            list->AddText({right,a.y+(height-ImGui::GetFontSize())*.5f},muted,m.hint.c_str());
            right-=12;ImGui::PopFont();
        }
        ImGui::RenderTextEllipsis(list,{a.x+32,y},{right,a.y+height},right,m.title.c_str(),nullptr,nullptr);
        ImGui::PopID();
    }
    ImGui::EndChild();
    if(pick>=0){
        const auto& r=actions[filtered[pick]];
        ImGui::CloseCurrentPopup();
        auto& s=renderer.getSettings();
        switch(r.kind){
        case 0:frameObject(world,cam,getSelectedObjectId());break;
        case 1:maxScene=!maxScene;break;
        case 2:s.showEditorGrid=!s.showEditorGrid;break;
        case 3:snap=!snap;break;
        case 4:saveProject(world,renderer,project,lua);break;
        case 5:buildDialog(project);break;
        case 6:maxScene=false;resetDock=true;workspaceMode=0;break;
        case 7:case 8:maxScene=false;deck.tab=r.kind==7?0:3;selectionType=r.kind==7?HierarchySelection::Atmosphere:HierarchySelection::StarLight;
            ImGui::SetWindowFocus("Inspector");break;
        case 9:case 10:{
            pushUndo(world);bool light=r.kind==9;
            auto* obj=world.createObject(light?"Point light":"Cube",light?ObjectShape::Empty:ObjectShape::Box,
                                         cam.Position+cam.Front*3.f);
            if(obj){obj->light.enabled=light;choose(obj->id);}break;
        }
        case 11:maxScene=false;ImGui::SetWindowFocus(allWindows[r.id]);break;
        case 12:maxScene=false;choose(r.id);frameObject(world,cam,r.id);break;
        case 16:maxScene=false;openScriptInEditor(r.control,project,lua);break;
        case 13:case 14:case 15:
            maxScene=false;
            if(r.kind==13)deck.reveal(r.control);
            if(r.kind==14 && world.findById(r.id)){
                choose(r.id);jumpGroup=r.section;jumpField=r.field;jumpFlash=1.f;
            }
            if(r.kind==15)deck.tab=r.id;
            ImGui::SetWindowFocus("Inspector");break;
        }
    }
    ImGui::EndPopup();
}
} // namespace Flux
namespace Flux {
void EditorUI::drawPerformance(RenderSystem& renderer,const World& world){
    const auto& sample=profileSample;
    const auto& total=sample.total;
    float width=ImGui::GetContentRegionAvail().x;
    ImGui::PushStyleVar(ImGuiStyleVar_FramePadding,{8,4});
    if(ImGui::Button(profileHold?"Resume":"Freeze",{80,0}))profileHold=!profileHold;
    if(width>360){
        ImGui::SameLine();
        if(ImGui::Button("Reset")){sampleIndex=validSamples=0;}
        ImGui::SameLine(0,16);ImGui::AlignTextToFramePadding();
        ImGui::TextDisabled("Frame %llu",static_cast<unsigned long long>(sample.id));
    }
    float p95=0.f;
    if(validSamples){
        auto sorted=frameTimes;
        int target=std::max(0,int(std::ceil(validSamples*.95f))-1);
        std::nth_element(sorted.begin(),sorted.begin()+target,sorted.begin()+validSamples);
        p95=sorted[target];
    }
    if(width>720*uiScale){
        ImGui::SameLine(0,24);
        ImGui::Text("Frame  %.2f ms",sample.frame);
        ImGui::SameLine(0,20);
        ImGui::TextDisabled("P95  %.2f ms",p95);
        ImGui::SameLine(0,20);
        if(sample.gpuValid)ImGui::TextColored(col(ice),"GPU  %.2f ms",total.gpu);
        else ImGui::TextDisabled("GPU timing unavailable");
    }
    ImGui::PopStyleVar();
    ImGui::Spacing();
    float remaining=ImGui::GetContentRegionAvail().y;
    bool wide=width>760*uiScale;
    const float h=std::clamp(remaining-12.f,120.f,336.f);
    float graphW=wide?std::max(.43f*width,width-528*uiScale):width;
    ImGui::BeginGroup();
    ImGui::InvisibleButton("##frametrace",{graphW,h});
    const auto p=ImGui::GetItemRectMin();
    auto* dl=ImGui::GetWindowDrawList();
    dl->AddRectFilled(p,{p.x+graphW,p.y+h},IM_COL32(16,16,18,255),8);
    float left=p.x+12,right=p.x+graphW-64,base=p.y+h-12;
    float top=std::max(16.667f,std::ceil(p95*1.18f/8.33333f)*8.33333f);
    auto y=[&](float v){return base-std::min(v/top,1.f)*(h-36);};
    for(float level:{.5f,1.f}){
        float sy=y(level*top);
        dl->AddLine({left,sy},{right,sy},Studio::stroke);
        char value[24];std::snprintf(value,sizeof(value),"%.1f",level*top);
        dl->AddText(codeFont?codeFont:ImGui::GetFont(),14.f,{right+12,sy-7},muted,value);
    }
    int slots=int(frameTimes.size());
    auto at=[&](int i){return (sampleIndex+slots-validSamples+i)%slots;};
    auto x=[&](int i){return right-(right-left)*(validSamples-1-i)/std::max(60,validSamples-1);};
    for(int pass=0;pass<(sample.gpuValid?2:1);pass++){
        auto& data=pass?gpuTimes:frameTimes;
        ImU32 tint=pass?ice:secondary;
        for(int i=1;i<validSamples;i++){
            ImVec2 a{x(i-1),y(data[at(i-1)])},b{x(i),y(data[at(i)])};
            if(pass)dl->AddQuadFilled(a,b,{b.x,base},{a.x,base},IM_COL32(56,189,248,26));
            dl->AddLine(a,b,tint,pass?1.7f:1.2f);
        }
    }
    if(ImGui::IsItemHovered() && validSamples){
        float px=ImGui::GetIO().MousePos.x;
        int n=std::clamp(int(std::round((px-right)/(right-left)*std::max(60,validSamples-1)))+validSamples-1,0,validSamples-1);
        dl->AddLine({x(n),p.y+8},{x(n),base},ink);
        ImGui::SetTooltip("Frame %.2f ms\nGPU %.2f ms",frameTimes[at(n)],gpuTimes[at(n)]);
    }
    ImGui::EndGroup();
    if(wide)ImGui::SameLine(0,16);
    ImGui::BeginGroup();
    ImGui::PushStyleVar(ImGuiStyleVar_CellPadding,{4,2});
    if(ImGui::BeginTable("##passes",5,ImGuiTableFlags_BordersInnerH|ImGuiTableFlags_SizingStretchProp)){
        ImGui::TableSetupColumn("Render pass",0,1.3f);
        for(auto name:{"CPU ms","GPU ms","Draws","Triangles"})ImGui::TableSetupColumn(name,0,1.f);
        ImGui::TableHeadersRow();
        static constexpr const char* names[]={"Prepare","Shadows","Geometry","Composite","Overlay","Total"};
        for(int j=0;j<=FrameMetrics::NumPhases;j++){
            const auto& m=j==FrameMetrics::NumPhases?total:sample.pass[j];
            ImGui::TableNextRow();ImGui::TableSetColumnIndex(0);
            ImGui::TextColored(col(j==FrameMetrics::NumPhases?ink:secondary),"%s",names[j]);
            ImGui::PushFont(codeFont,14.f);
            auto number=[&](int column,const char* fmt,auto value){
                ImGui::TableSetColumnIndex(column);
                char s[32];std::snprintf(s,sizeof(s),fmt,value);
                if(column==2 && !sample.gpuValid)std::strcpy(s,"-");
                float gap=ImGui::GetContentRegionAvail().x-ImGui::CalcTextSize(s).x;
                if(gap>0)ImGui::SetCursorPosX(ImGui::GetCursorPosX()+gap);
                ImGui::TextUnformatted(s);
            };
            number(1,"%.2f",m.cpu);number(2,"%.2f",m.gpu);number(3,"%u",m.draws);
            if(m.triangles>=1000000)number(4,"%.2f M",double(m.triangles)*1.e-6);
            else number(4,"%llu",static_cast<unsigned long long>(m.triangles));
            ImGui::PopFont();
        }
        ImGui::EndTable();
    }
    ImGui::PopStyleVar();ImGui::EndGroup();
    if(ImGui::IsItemHovered())ImGui::SetTooltip("Renderer only, excluding editor UI\nTriangles include depth and reflection passes");
    const auto& physics=world.physicsStats();
    if(physics.ticks){
        ImGui::Spacing();
        ImGui::Separator();
        ImGui::TextWrapped("Physics   %.2f ms     %d ticks at 120 Hz     %d bodies     %d sleeping     %d contacts",
            physics.stepMs,physics.steps,physics.bodies,physics.sleeping,physics.contacts);
        if(physics.droppedSeconds>.001)
            ImGui::TextDisabled("Catch-up limit reached. %.3f s skipped",physics.droppedSeconds);
    }
}
} // namespace Flux
namespace Flux {
bool EditorUI::verifyEditing(World& world,RenderSystem& renderer,LuaEngine& lua){
    if(!CodeEditor::verify(lua))return false;
    // Exercise production commands with an isolated history, without needing a GUI context.
    History log;
    auto* item=world.getObjects().empty()?nullptr:world.findById(world.getObjects().front().id);
    if(!item)return false;
    auto pos=item->position;
    for(int i=1;i<=30;i++){
        log.edit(History::Properties(*item),778);
        item->position.x=pos.x+.025f*i;
    }
    log.finish();
    if(log.steps()!=1 || !log.exchange(world,renderer,lua,false) || item->position!=pos)return false;
    if(!log.exchange(world,renderer,lua,true) || std::abs(item->position.x-pos.x-.75f)>.001f)return false;
    if(!log.exchange(world,renderer,lua,false))return false;
    auto& fx=renderer.getSettings();
    const float prior=fx.exposure;
    log.edit(History::Appearance(world,fx));fx.exposure=.33f;
    if(log.canRedo() || !log.exchange(world,renderer,lua,false) || fx.exposure!=prior)return false;
    log.structural(world);
    int id=world.createObject("Camera editor test",ObjectShape::Empty,{0,0,0})->id;
    auto* c=world.findById(id);
    log.edit(History::Properties(*c));
    c->camera.enabled=true;c->camera.effects.emplace_back();c->audio.volume=.314f;
    if(!log.exchange(world,renderer,lua,false) || c->camera.enabled || !c->camera.effects.empty())return false;
    if(!log.exchange(world,renderer,lua,false) || world.findById(id))return false;
    if(!log.exchange(world,renderer,lua,true) || !log.exchange(world,renderer,lua,true))return false;
    c=world.findById(id);
    if(!c || !c->camera.enabled || c->camera.effects.size()!=1 || c->audio.volume!=.314f)return false;
    return log.exchange(world,renderer,lua,false) && log.exchange(world,renderer,lua,false) && !world.findById(id);
}
} // namespace Flux

namespace Flux {
void EditorUI::helpDialog(){
    if(showHelp){ImGui::OpenPopup("Flux3D##help");showHelp=false;}
    if(!ImGui::IsPopupOpen("Flux3D##help"))return;
    auto size=ImGui::GetIO().DisplaySize;
    ImGui::SetNextWindowSize({std::min(size.x-32,610*uiScale),std::min(size.y-36,466*uiScale)});
    ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding,{20,16});
    bool open=true;
    if(ImGui::BeginPopupModal("Flux3D##help",&open,ImGuiWindowFlags_NoResize|ImGuiWindowFlags_NoSavedSettings)){
        const char* tabs[]={"Быстрый старт","Управление","О движке"};
        for(int i=0;i<3;i++){
            if(i)ImGui::SameLine(0,8);
            ImGui::PushStyleColor(ImGuiCol_Button,i==helpPage?rgba(55,74,92):rgba(39,39,43));
            if(ImGui::Button(tabs[i]))helpPage=i;
            ImGui::PopStyleColor();
        }
        ImGui::Spacing();ImGui::Separator();ImGui::Spacing();
        ImGui::BeginChild("##read",ImVec2(0,-ImGui::GetFrameHeightWithSpacing()-6));
        auto note=[](const char* title,const char* body){
            ImGui::PushFont(nullptr,16);ImGui::TextColored(col(ice),"%s",title);ImGui::PopFont();
            ImGui::TextWrapped("%s",body);ImGui::Spacing();ImGui::Spacing();
        };
        if(helpPage==0){
            note("01    Осмотр сцены","Удерживай правую кнопку мыши и двигайся клавишами WASD. Выбери объект в Scene или Hierarchy и используй Frame selection на панели сцены.");
            note("02    Свой проект","В File выбери New project → Pickup run. Открой Game.lua через Ctrl+K, измени radius и сохрани код через Ctrl+S.");
            note("03    Объекты и материалы","Добавь куб через плюс в Hierarchy. Перетащи материал из Project на куб. Кнопка Edit graph в Inspector откроет граф.");
            note("04    Проверка","Нажми Play. Если есть пол, по сцене можно ходить. Esc вернёт сцену к состоянию до запуска.");
            if(currentProject && std::filesystem::is_regular_file(std::filesystem::u8path(currentProject->getScriptsDir())/"Range.lua"))note("Foundry 07","В Models включи All parts. Для правки тира открой Range.lua через Ctrl+K. В Play клавиша G поднимает мишени.");
            note("05    Сборка","В Build выбери стартовую сцену, включи Create ZIP for sharing и нажми Build player. Передай ZIP из папки Builds.");
        }else if(helpPage==1){
            if(ImGui::BeginTable("keys",2,ImGuiTableFlags_BordersInnerH)){
                ImGui::TableSetupColumn("key",ImGuiTableColumnFlags_WidthFixed,164*uiScale);
                ImGui::TableSetupColumn("action");
                char transforms[20],focus[20],snapKey[]={deck.keys[4],0},gridKey[]={deck.keys[5],0};
                std::snprintf(transforms,sizeof(transforms),"%c / %c / %c",deck.keys[0],deck.keys[1],deck.keys[2]);
                std::snprintf(focus,sizeof(focus),"%c / F2",deck.keys[3]);
                const char* rows[][2]={{"Ctrl+K","Найти команду"},{"Ctrl+O / Ctrl+N","Открыть проект / создать сцену"},
                {"Ctrl+S / Ctrl+Shift+S","Сохранить / сохранить как"},{transforms,"Перемещение, вращение, масштаб"},
                {snapKey,"Привязка к шагу"},{gridKey,"Сетка"},{focus,"Приблизить объект / переименовать"},{"Ctrl+D / Delete","Скопировать группу / удалить"},
                {"Ctrl+Z / Ctrl+Y","Отменить / повторить"},{"Shift+Space","Развернуть сцену"},{"Ctrl+P / Esc","Запустить / остановить"},
                {"Tab","Захватить или отпустить мышь в Play"},{"WASD / Shift / Space","Ходьба, бег, прыжок в режиме прогулки"}};
                for(auto& row:rows){
                    ImGui::TableNextRow();ImGui::TableNextColumn();Studio::pushMono(14);ImGui::TextColored(col(ice),"%s",row[0]);ImGui::PopFont();
                    ImGui::TableNextColumn();ImGui::TextWrapped("%s",row[1]);
                }
                ImGui::EndTable();
            }
        }else{
            ImGui::Spacing();ImGui::PushFont(brandFont,26);ImGui::TextUnformatted("Flux3D");ImGui::PopFont();
            ImGui::TextDisabled("1.1.0    /    Windows x64    /    OpenGL 3.3");
            ImGui::Spacing();ImGui::Spacing();
            note("Разработчик","@meteor_dev");
            note("Папка проекта","File > Open project folder открывает исходные сцены, материалы и скрипты текущего проекта.");
            note("Компоненты","Сведения о библиотеках и лицензиях находятся в Engine/THIRD_PARTY.txt.");
        }
        ImGui::EndChild();
        if(ImGui::Button("Закрыть",{104*uiScale,0}) || ImGui::IsKeyPressed(ImGuiKey_Escape,false))ImGui::CloseCurrentPopup();
        ImGui::EndPopup();
    }
    ImGui::PopStyleVar();
}
} // namespace Flux
