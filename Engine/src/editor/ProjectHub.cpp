#include "editor/EditorUI.h"
#include "editor/StudioIcons.h"
#include "editor/StudioStyle.h"
#include "core/FrameCapture.h"
#include "renderer/Shader.h"
#include <glad/glad.h>
#include <GLFW/glfw3.h>
#include <imgui_impl_glfw.h>
#include <imgui_impl_opengl3.h>
#include <filesystem>
#include <cstdio>
#include <iostream>

namespace Flux {
namespace {
namespace fs=std::filesystem;
using namespace Studio;

// Bake the cover once at startup. No scene, material or project files are read.
struct Cover {
    GLuint texture=0;
    Cover(){
        Shader shader;
        if(!shader.loadFromFiles("Project browser","shaders/hub.vert","shaders/hub.frag"))return;
        GLint previous=0,program=0,array=0;
        glGetIntegerv(GL_DRAW_FRAMEBUFFER_BINDING,&previous);
        glGetIntegerv(GL_CURRENT_PROGRAM,&program);
        glGetIntegerv(GL_VERTEX_ARRAY_BINDING,&array);
        bool cull=glIsEnabled(GL_CULL_FACE),depth=glIsEnabled(GL_DEPTH_TEST);
        constexpr int w=1024,h=1536;
        GLuint fbo=0,z=0,vao=0;
        glGenFramebuffers(1,&fbo);
        glBindFramebuffer(GL_DRAW_FRAMEBUFFER,fbo);
        glGenTextures(1,&texture);
        glBindTexture(GL_TEXTURE_2D,texture);
        glTexImage2D(GL_TEXTURE_2D,0,GL_RGBA8,w,h,0,GL_RGBA,GL_UNSIGNED_BYTE,nullptr);
        glTexParameteri(GL_TEXTURE_2D,GL_TEXTURE_MIN_FILTER,GL_LINEAR_MIPMAP_LINEAR);
        glTexParameteri(GL_TEXTURE_2D,GL_TEXTURE_MAG_FILTER,GL_LINEAR);
        glTexParameteri(GL_TEXTURE_2D,GL_TEXTURE_WRAP_S,GL_CLAMP_TO_EDGE);
        glTexParameteri(GL_TEXTURE_2D,GL_TEXTURE_WRAP_T,GL_CLAMP_TO_EDGE);
        glFramebufferTexture2D(GL_DRAW_FRAMEBUFFER,GL_COLOR_ATTACHMENT0,GL_TEXTURE_2D,texture,0);
        glGenRenderbuffers(1,&z);
        glBindRenderbuffer(GL_RENDERBUFFER,z);
        glRenderbufferStorage(GL_RENDERBUFFER,GL_DEPTH_COMPONENT24,w,h);
        glFramebufferRenderbuffer(GL_DRAW_FRAMEBUFFER,GL_DEPTH_ATTACHMENT,GL_RENDERBUFFER,z);
        glGenVertexArrays(1,&vao);
        glBindVertexArray(vao);
        glViewport(0,0,w,h);
        glDisable(GL_CULL_FACE);glEnable(GL_DEPTH_TEST);
        glClearColor(.036f,.054f,.084f,1);
        glClear(GL_COLOR_BUFFER_BIT|GL_DEPTH_BUFFER_BIT);
        shader.use();
        glDrawArraysInstanced(GL_TRIANGLES,0,96*6,1440);
        glUseProgram(program);
        glBindVertexArray(array);
        glBindFramebuffer(GL_DRAW_FRAMEBUFFER,previous);
        glGenerateMipmap(GL_TEXTURE_2D);
        glBindTexture(GL_TEXTURE_2D,0);
        glDeleteFramebuffers(1,&fbo);
        glDeleteRenderbuffers(1,&z);
        glDeleteVertexArrays(1,&vao);
        if(cull)glEnable(GL_CULL_FACE);
        if(!depth)glDisable(GL_DEPTH_TEST);
    }
    ~Cover(){if(texture)glDeleteTextures(1,&texture);}
};
struct HubEntry {std::string folder,title,scene;};
std::vector<HubEntry> projects(const std::string& recent){
    std::vector<HubEntry> entries;
    auto add=[&](const std::string& path){
        if(path.empty())return;
        ProjectManager item;
        if(!item.openProject(path))return;
        auto& info=item.getProject();
        auto scene=info.activeScene;
        if(fs::is_regular_file(fs::u8path(item.getScriptsDir())/"Range.lua") &&
           (scene=="Hall.fluxscene" || scene=="Range.fluxscene"))
            scene="Демо  ·  Завод и тир  ·  Play";
        entries.push_back({path,info.name,scene});
    };
    add(recent);
    for(auto& name:ProjectManager::listProjects()){
        auto path=std::string(ProjectManager::workspace)+"/"+name;
        if(path!=recent)add(path);
    }
    return entries;
}
void printAt(float x,float y,const char* text,ImFont* font,float size,ImU32 color,float width=0){
    auto* dl=ImGui::GetWindowDrawList();
    ImGui::PushFont(font,size);
    if(width>0)dl->PushClipRect({x,y-2},{x+width,y+size+4},true);
    dl->AddText({std::round(x),std::round(y)},ImGui::GetColorU32(color),text);
    if(width>0)dl->PopClipRect();
    ImGui::PopFont();
}
bool hubRow(const char* id,ImFont* face,Mark mark,const char* title,const char* detail,bool current=false){
    ImVec2 a=ImGui::GetCursorScreenPos();
    ImVec2 b(a.x+ImGui::GetContentRegionAvail().x,a.y+60);
    bool clicked=ImGui::InvisibleButton(id,{std::max(1.f,b.x-a.x),60},ImGuiButtonFlags_EnableNav);
    if(!ImGui::IsItemVisible())return false;
    bool hover=ImGui::IsItemHovered() || (ImGui::IsItemFocused() && ImGui::GetIO().NavVisible);
    float t=ease(ImGui::GetItemID()^0x1534u,hover?1.f:0.f);
    auto* dl=ImGui::GetWindowDrawList();
    dl->AddRectFilled(a,b,mix(current?IM_COL32(25,31,38,235):IM_COL32(20,20,24,186),IM_COL32(31,39,48,250),t),12);
    dl->AddRect(a,b,mix(stroke,IM_COL32(56,189,248,146),t),12);
    glyph(dl,mark,{a.x+16,a.y+22},16,current?accent:mix(label,accent,t));
    printAt(a.x+44,a.y+10,title,face,17,white,b.x-a.x-84);
    printAt(a.x+44,a.y+32,detail,nullptr,15,muted,b.x-a.x-84);
    const auto x=b.x-24+3*t;
    ImVec2 chevron[]={{x,a.y+26},{x+4,a.y+30},{x,a.y+34}};
    dl->AddPolyline(chevron,3,mix(muted,accent,t),0,1.5f);
    if(hover && ImGui::IsItemHovered())ImGui::SetMouseCursor(ImGuiMouseCursor_Hand);
    return clicked;
}
}

bool EditorUI::chooseProject(GLFWwindow* native,const LaunchOptions& opt,FrameCapture& capture,
                             unsigned target,ProjectManager& project,World& world,RenderSettings& settings){
    Cover cover;
    auto entries=projects(savedProjectDir);
    const char* names[]={"Пустая сцена","Студия материалов","Орбитальная станция","Сбор сфер"};
    const char* details[]={"Сетка, камера и свет","Готовая сцена с пятью материалами","Пример сцены в невесомости",
                           "Мини-игра с управлением WASD и кодом на Lua"};
    const Mark icons[]={Mark::Box,Mark::Material,Mark::Orbit,Mark::Play};
    std::string error,pending;
    char name[128]={};
    int preset=opt.headless() && opt.panel=="NewProject"?1:-1;
    bool focusName=preset>=0;
    bool shown=false;
    int frame=0;
    auto& io=ImGui::GetIO();
    while(!glfwWindowShouldClose(native)){
        glfwPollEvents();
        int w=0,h=0;glfwGetFramebufferSize(native,&w,&h);
        if(opt.headless()){w=opt.width;h=opt.height;}
        if(!w || !h){glfwWaitEventsTimeout(.12);continue;}
        ++frame;
        glBindFramebuffer(GL_FRAMEBUFFER,target);
        glViewport(0,0,w,h);
        glClearColor(.0353f,.0353f,.0431f,1);
        glClear(GL_COLOR_BUFFER_BIT);
        ImGui_ImplOpenGL3_NewFrame();
        ImGui_ImplGlfw_NewFrame();
        if(opt.headless()){io.DisplaySize={float(w),float(h)};io.DisplayFramebufferScale={1,1};io.DeltaTime=1.f/60;}
        if(opt.headless() && opt.panel=="TestHub" && frame==4){
            io.AddKeyEvent(ImGuiKey_Enter,true);
        }
        ImGui::NewFrame();
        const float W=io.DisplaySize.x,H=io.DisplaySize.y;
        const bool compact=W<808 || H<480;
        float split=compact?0.f:std::min(W-440.f,std::round(W*.42f));
        float width=std::min(W-split-48,512.f);
        float x=split+std::round((W-split-width)*.5f);
        auto* bg=ImGui::GetBackgroundDrawList();
        if(split>0){
            bg->AddRectFilled({0,0},{split,H},IM_COL32(9,14,21,255));
            float artW=std::min(split*1.35f,H*2.f/3);
            float dy=(H-artW*1.5f)*.5f,dx=(split-artW)*.5f;
            bg->PushClipRect({0,0},{split,H},true);
            if(cover.texture)bg->AddImage((ImTextureID)(intptr_t)cover.texture,{dx,dy},{split-dx,H-dy},{0,1},{1,0});
            bg->AddRectFilledMultiColor({0,0},{split,112},IM_COL32(9,14,21,255),IM_COL32(9,14,21,255),IM_COL32(9,14,21,0),IM_COL32(9,14,21,0));
            bg->PopClipRect();
            bg->AddLine({split,0},{split,H},stroke);
        }
        ImGui::SetNextWindowPos({0,0});ImGui::SetNextWindowSize({W,H});
        ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding,{0,0});
        ImGui::Begin("##ProjectBrowser",nullptr,ImGuiWindowFlags_NoDecoration|ImGuiWindowFlags_NoDocking|
            ImGuiWindowFlags_NoMove|ImGuiWindowFlags_NoBackground|ImGuiWindowFlags_NoSavedSettings|ImGuiWindowFlags_NoScrollWithMouse);
        ImGui::PopStyleVar();
        auto* dl=ImGui::GetWindowDrawList();
        float brandX=compact?x:32,brandY=compact?16:32;
        glyph(dl,Mark::Logo,{brandX,brandY+4},24,accent);
        printAt(brandX+36,brandY,"Flux3D",brandFont,26,white);
        printAt(brandX+116,brandY+8,"1.1.0",codeFont,14,label);
        if(!compact)printAt(32,H-48,"Разработчик  @meteor_dev",nullptr,15,label);
        else printAt(x+width-100,brandY+6,"@meteor_dev",nullptr,15,muted);
        float top=compact?64.f:std::max(32.f,std::round((H-std::min(592.f,384.f+68.f*entries.size()))*.5f));
        bool enter=ImGui::IsKeyPressed(ImGuiKey_Enter,false) || ImGui::IsKeyPressed(ImGuiKey_KeypadEnter,false);
        bool esc=ImGui::IsKeyPressed(ImGuiKey_Escape,false);
        if(preset<0){
            printAt(x,top,"Проекты",strong,26,white);
            ImGui::SetCursorScreenPos({x+width-116,top});
            ImGui::PushStyleColor(ImGuiCol_Button,IM_COL32(20,40,52,255));
            ImGui::PushStyleColor(ImGuiCol_Text,accent);
            if(ImGui::Button("Открыть…",{116,32}) || (io.KeyCtrl && ImGui::IsKeyPressed(ImGuiKey_O,false)))
                pending=browseProject();
            ImGui::PopStyleColor(2);
            ImGui::SetItemTooltip("Выбрать project.fluxproj    Ctrl+O");
            float y=top+52,room=std::max(62.f,H-y-(compact?20:top)-324);
            float listHeight=std::min(std::max(62.f,std::floor(room/68)*68.f),std::max(68.f,68.f*entries.size()));
            ImGui::SetCursorScreenPos({x,y});
            ImGui::BeginChild("##Projects",{width,listHeight});
            ImGui::PushStyleVar(ImGuiStyleVar_ItemSpacing,{8,8});
            if(entries.empty())ImGui::TextDisabled("Выберите проект на диске или создайте новый");
            for(auto& entry:entries){
                auto sub=entry.scene;
                if(savedProjectDir==entry.folder)sub+="    ·    Последний проект";
                if(hubRow(entry.folder.c_str(),strong,Mark::Folder,entry.title.c_str(),sub.c_str(),entry.folder==savedProjectDir))
                    pending=entry.folder;
                ImGui::SetItemTooltip("%s",entry.folder.c_str());
            }
            ImGui::PopStyleVar();ImGui::EndChild();
            if(error.empty() && enter && pending.empty() && !io.NavVisible && !entries.empty())pending=entries.front().folder;
            y+=listHeight+20;
            printAt(x,y,"Новый проект",strong,20,white);
            y+=36;
            ImGui::SetCursorScreenPos({x,y});
            ImGui::BeginChild("##Templates",{width,std::max(42.f,H-y-8)});
            ImGui::PushStyleVar(ImGuiStyleVar_ItemSpacing,{8,8});
            for(int i:{3,0,1,2})if(hubRow(names[i],strong,icons[i],names[i],details[i])){
                preset=i;focusName=true;error.clear();
                name[0]=0;
            }
            ImGui::PopStyleVar();ImGui::EndChild();
        }else{
            float y=std::max(top,std::round((H-256)*.5f));
            printAt(x,y,"Новый проект",strong,26,white);
            printAt(x,y+40,names[preset],nullptr,17,label);
            printAt(x,y+84,"Название проекта",nullptr,16,label);
            ImGui::SetCursorScreenPos({x,y+108});
            ImGui::SetNextItemWidth(width);
            if(focusName){ImGui::SetKeyboardFocusHere();focusName=false;}
            ImGui::PushStyleVar(ImGuiStyleVar_FramePadding,{12,10});
            bool submit=ImGui::InputTextWithHint("##Name","Мой проект",name,sizeof(name),ImGuiInputTextFlags_EnterReturnsTrue);
            ImGui::PopStyleVar();
            const auto path=fs::u8path(ProjectManager::workspace)/fs::u8path(name);
            std::error_code ec;
            std::string file=name;
            bool valid=!file.empty() && file.find_first_of("\\/:*?\"<>|")==std::string::npos && file.back()!='.' && file.back()!=' ';
            bool exists=valid && fs::exists(path,ec);
            auto caption=exists?std::string("Это имя уже занято"):!valid && *name?std::string("Проверьте название проекта"):"Projects / "+file;
            printAt(x,y+156,caption.c_str(),nullptr,15,muted,width);
            ImGui::SetCursorScreenPos({x,y+196});
            if(ImGui::Button("Назад",{104,36}) || esc){preset=-1;error.clear();}
            ImGui::SameLine(0,12);
            ImGui::BeginDisabled(!valid || exists || preset<0);
            ImGui::PushStyleColor(ImGuiCol_Button,accent);ImGui::PushStyleColor(ImGuiCol_ButtonHovered,IM_COL32(137,218,255,255));
            ImGui::PushStyleColor(ImGuiCol_Text,base);
            if((ImGui::Button("Создать",{width-116,36}) || submit) && valid && !exists && preset>=0){
                if(createTemplate(file,preset))pending=path.generic_u8string();
                else error="Не удалось создать проект. Проверьте права на запись";
            }
            ImGui::PopStyleColor(3);ImGui::EndDisabled();
        }
        if(!error.empty()){
            ImGui::SetNextWindowPos({W*.5f,H*.5f},ImGuiCond_Always,{.5f,.5f});
            ImGui::OpenPopup("Flux3D");
            if(ImGui::BeginPopupModal("Flux3D",nullptr,ImGuiWindowFlags_AlwaysAutoResize)){
                ImGui::PushTextWrapPos(340);ImGui::TextUnformatted(error.c_str());ImGui::PopTextWrapPos();
                if(ImGui::Button("Закрыть") || esc){error.clear();ImGui::CloseCurrentPopup();}
                ImGui::EndPopup();
            }
        }
        if(!pending.empty()){
            ImGui::GetForegroundDrawList()->AddRectFilled({0,0},{W,H},IM_COL32(9,9,11,210));
            ImGui::GetForegroundDrawList()->AddText({W*.5f-72,H*.5f-8},white,"Загрузка проекта…");
        }
        ImGui::End();
        ImGui::Render();ImGui_ImplOpenGL3_RenderDrawData(ImGui::GetDrawData());
        if(opt.headless()){
            if(capture.record(opt,w,h)){
                if(opt.panel=="TestHub"){capture.failed=true;std::cerr<<"[FAIL] Hub Enter"<<std::endl;}
                return false;
            }
        }else{
            glfwSwapBuffers(native);
            if(!shown){glfwShowWindow(native);shown=true;}
        }
        if(!pending.empty()){
            ProjectManager next;
            if(next.openProject(pending) && next.loadScene(next.getProject().activeScene,world,settings)){
                project=std::move(next);
                if(opt.panel=="TestHub"){
                    io.AddKeyEvent(ImGuiKey_Enter,false);
                    std::cout<<"[OK] Hub opened "<<project.getProject().name<<std::endl;
                }
                return true;
            }
            pending.clear();error="Не удалось открыть проект. Проверьте файл проекта и стартовую сцену";
        }
        if(!opt.headless() && !io.WantTextInput)glfwWaitEventsTimeout(.008);
    }
    return false;
}
} // namespace Flux
