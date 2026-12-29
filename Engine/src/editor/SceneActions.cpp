#include "editor/EditorUI.h"
#include "editor/StudioWidgets.h"
#include "renderer/RenderSystem.h"
#include "scripting/LuaEngine.h"
#include <imgui.h>
#include <filesystem>
#include <cstdio>

namespace fs=std::filesystem;
namespace Flux {
namespace {
bool available(const fs::path& folder,const std::string& filename){
    return !filename.empty() && filename.find_first_of("\\/:*?\"<>\r\n|")==std::string::npos &&
        filename.back()!='.' && filename.back()!=' ' && !fs::exists(folder/fs::u8path(filename));
}
bool startScene(World& w,RenderSettings& s,int preset,ProjectManager& project){
    if(preset==2)return true; // World::initialize creates the orbital example
    w.clearAllObjects();
    s.skyMode=2;s.exposure=1.f;s.volumetricEnabled=false;s.showEditorGrid=true;
    s.ssaoEnabled=true;s.ssaoIntensity=.88f;s.vignetteStrength=.115f;s.bloom=.35f;
    w.setGravity({0,-9.81f,0});w.setLightPos({-4.f,8.f,5.f});
    w.setLightColor({1.f,.94f,.845f});w.setLightIntensity(7.f);
    if(preset==4){
        s.editableEnvironment=true;
        s.planarReflections=false;
        s.bakedLighting=false;
        return !s.environmentFile.empty();
    }
    if(preset!=1 && preset!=3)return true;
    auto model=[&](const char* name,ObjectShape shape,glm::vec3 pos,glm::vec3 size,glm::vec3 albedo,float rough,float metal){
        auto* o=w.createObject(name,shape,pos,size);
        o->mesh.albedo=albedo;o->mesh.roughness=rough;o->mesh.metallic=metal;
        return o->id;
    };
    model("Studio floor",ObjectShape::Box,{0,-.08f,0},{34,.16f,34},{.41f,.418f,.43f},.63f,0);
    if(preset==3){
        std::error_code ec;
        auto dir=fs::u8path(project.getScriptsDir());
        std::string file="Game.lua";
        for(int i=2;fs::exists(dir/file);++i)file="Game"+std::to_string(i)+".lua";
        if(!fs::copy_file("templates/Game.lua",dir/file,fs::copy_options::none,ec))return false;
        auto* game=w.createObject("Game",ObjectShape::Empty);
        game->script.enabled=true;
        game->script.scriptPath=file;
        auto* floor=w.findByName("Studio floor");
        floor->name="Courtyard";
        floor->mesh.albedo={.089f,.106f,.135f};
        floor->mesh.roughness=.38f;
        s.showEditorGrid=false;
        for(int side:{-1,1}){
            const auto trim=glm::vec3(.11f,.175f,.23f);
            model("Side wall",ObjectShape::Box,{side*8.f,1,0},{.4f,2,21},trim,.48f,.33f);
            model("End wall",ObjectShape::Box,{0,1,side*10.4f},{16,2,.4f},trim,.48f,.33f);
            for(int i=-2;i<=2;++i){
                auto id=model("Light strip",ObjectShape::Box,{side*7.75f,.86f,4.f*i},
                             {.15f,1.72f,.1f},{.9f,.55f,.15f},.33f,0);
                auto& strip=w.findById(id)->mesh;
                strip.emissionColor=strip.albedo;strip.emissionStrength=1.1f;
            }
        }
        const glm::vec3 route[]={{2,1,4},{-2,1,2},{-5,1,-1},{-3,1,-5},{2,1,-5},{5,1,0}};
        for(auto pos:route){
            model("Marker",ObjectShape::Cylinder,{pos.x,.025f,pos.z},{1.4f,.05f,1.4f},{.02f,.034f,.062f},.35f,.48f);
            auto* item=w.createObject("Pickup",ObjectShape::Sphere,pos,glm::vec3(.54f));
            item->mesh.albedo={.04f,.46f,.95f};
            item->mesh.emissionColor=item->mesh.albedo;
            item->mesh.emissionStrength=1.8f;
            item->collider.enabled=false;
            w.rebuildPhysicsBody(*item);
        }
        return true;
    }
    model("Plinth",ObjectShape::Box,{0,.3f,0},{7,.6f,2.4f},{.108f,.117f,.124f},.32f,.22f);
    auto copper=model("Copper",ObjectShape::Sphere,{-2.f,1.42f,0},glm::vec3(1.64f),{.925f,.472f,.271f},.22f,1);
    auto stone=model("Stone",ObjectShape::Sphere,{0,1.42f,0},glm::vec3(1.64f),{.765f,.76f,.725f},.275f,0);
    model("Brushed steel",ObjectShape::Sphere,{2.f,1.42f,0},glm::vec3(1.64f),{.39f,.42f,.45f},.395f,.94f);
    auto* fill=w.createObject("Rim light",ObjectShape::Empty,{3.4f,3.8f,-2.5f});
    fill->light.enabled=true;fill->light.color={.72f,.83f,1.f};fill->light.range=11;fill->light.intensity=8;
    for(int i=1;i<MaterialGraph::Presets;i++){
        auto file=std::string(MaterialGraph::presetName(i))+".fluxmat";
        const auto path=project.getProject().rootDir+"/Assets/Materials/"+file;
        const auto sample=MaterialGraph::example(i).serialize();
        if(!ProjectManager::saveText(path,sample,false)){
            MaterialGraph existing;std::string why;
            if(!existing.load(path,why) || existing.serialize()!=sample)continue;
        }
        if(i==1)w.findById(copper)->mesh.materialGraph=file;
        if(i==3)w.findById(stone)->mesh.materialGraph=file;
    }
    return true;
}
}
bool EditorUI::createTemplate(const std::string& name,int preset){
    ProjectManager project;
    World fresh;
    if(!fresh.initialize() || !project.createProject(name))return false;
    RenderSettings settings;
    if(!startScene(fresh,settings,preset,project))return false;
    settings.assetRoot=project.getProject().rootDir+"/Assets";
    return project.saveScene("Main.fluxscene",fresh,settings);
}
bool EditorUI::mayClose(){
    if(!history.dirty() && !scriptEditor.dirty() && !shaderEditor.dirty() && !graphEditor.dirty() && !publishTask.valid())return true;
    requestScene(Intent::Exit);return false;
}
void EditorUI::requestScene(Intent intent,const std::string& path){
    pendingScene=intent;requestedFile=path;fileError.clear();
    askUnsaved=(history.dirty() && intent!=Intent::SaveAs) || (intent==Intent::Exit && publishTask.valid());
    if(intent==Intent::Exit || intent==Intent::OpenProject || intent==Intent::NewProject)
        askUnsaved |= scriptEditor.dirty() || shaderEditor.dirty() || graphEditor.dirty();
    scenePrompt=!askUnsaved;
}
void EditorUI::adoptScene(World& w,RenderSystem& renderer,ProjectManager& project,LuaEngine& lua){
    history.clear();pendingFocus=false;selectedObjectId=revealObject=0;hierarchySearch[0]=0;
    sceneViewPending=true;
    pickFocus=dragSplit=false;dragEdit.reset();draggingAxis=-1;maxScene=false;
    selectionType=HierarchySelection::Atmosphere;
    if(bool(renderer.getEnvironment())!=!renderer.getSettings().environmentFile.empty())resetDock=true;
    renderer.resetHistory();lua.resetObjectScripts();saveLayout(project.getProject().rootDir);
    notice("Opened "+project.getProject().activeScene);
    lua.appendLog("[Scene] "+project.getProject().activeScene+"  ("+std::to_string(w.getObjects().size())+" objects)");
}
void EditorUI::sceneDialogs(World& world,RenderSystem& renderer,ProjectManager& project,LuaEngine& lua){
    auto width=std::min(464.f*uiScale,ImGui::GetIO().DisplaySize.x-32);
    if(askUnsaved){ImGui::OpenPopup("Pending changes");askUnsaved=false;}
    if(ImGui::IsPopupOpen("Pending changes"))ImGui::SetNextWindowSize({width,0});
    if(ImGui::BeginPopupModal("Pending changes",nullptr,ImGuiWindowFlags_AlwaysAutoResize)){
        if(publishTask.valid() && pendingScene==Intent::Exit){
            ImGui::TextWrapped("A build is running. Wait for it to finish before closing the editor");
            if(progress)ImGui::ProgressBar(progress->load(),{-1,12});
            if(ImGui::Button("Keep editing")){pendingScene=Intent::None;ImGui::CloseCurrentPopup();}
        }else if(!history.dirty() && !scriptEditor.dirty() && !shaderEditor.dirty() && !graphEditor.dirty()){
            scenePrompt=true;ImGui::CloseCurrentPopup();
        }else{
            const bool leaving=pendingScene==Intent::Exit || pendingScene==Intent::OpenProject || pendingScene==Intent::NewProject;
            if(leaving)ImGui::TextWrapped("Save changes in this project?");
            else ImGui::TextWrapped("Save edits to %s?",project.getProject().activeScene.c_str());
            if(leaving && scriptEditor.dirty())ImGui::BulletText("Lua files");
            if(leaving && shaderEditor.dirty())ImGui::BulletText("Shader files");
            if(leaving && graphEditor.dirty())ImGui::BulletText("Shader graph");
            if(leaving && history.dirty())ImGui::BulletText("%s",project.getProject().activeScene.c_str());
            ImGui::Spacing();
            float w=(ImGui::GetContentRegionAvail().x-16)/3;
            if(ImGui::Button("Save",{w,0})){
                if(leaving && !scriptEditor.saveAll(lua,renderer))fileError=scriptEditor.lastError;
                else if(leaving && !shaderEditor.saveAll(lua,renderer))fileError=shaderEditor.lastError;
                else if(leaving && graphEditor.dirty() && !graphEditor.save(project,renderer))fileError=graphEditor.lastError;
                else{
                    if(history.dirty())saveProject(world,renderer,project,lua);
                    if(!history.dirty()){scenePrompt=true;ImGui::CloseCurrentPopup();}
                    else fileError="Save failed. Scene is still open";
                }
            }
            ImGui::SameLine();
            if(ImGui::Button("Discard",{w,0})){scenePrompt=true;ImGui::CloseCurrentPopup();}
            ImGui::SameLine();
            if(ImGui::Button("Cancel",{-1,0}) || ImGui::IsKeyPressed(ImGuiKey_Escape,false)){
                pendingScene=Intent::None;ImGui::CloseCurrentPopup();
            }
            if(!fileError.empty())ImGui::TextWrapped("%s",fileError.c_str());
        }
        ImGui::EndPopup();
    }
    if(scenePrompt){
        scenePrompt=false;fileError.clear();
        if(pendingScene==Intent::Exit){readyToClose=true;return;}
        if(pendingScene==Intent::OpenScene || pendingScene==Intent::Reload){
            auto scene=pendingScene==Intent::Reload?project.getProject().activeScene:requestedFile;
            if(project.loadScene(scene,world,renderer.getSettings()))adoptScene(world,renderer,project,lua);
            else {notice("Could not open "+scene);lua.appendLog("[Error] Could not load "+scene);}
            pendingScene=Intent::None;
        }else if(pendingScene==Intent::OpenProject)ImGui::OpenPopup("Open project");
        else{
            startingTemplate=pendingScene==Intent::Example?2:0;
            const char* base=pendingScene==Intent::NewProject?"New project":startingTemplate==2?"Orbit":"Untitled";
            std::snprintf(modalInputBuf,sizeof(modalInputBuf),"%s",base);
            ImGui::OpenPopup("Scene file");
        }
    }
    if(ImGui::IsPopupOpen("Open project"))ImGui::SetNextWindowSize({width,0});
    if(ImGui::BeginPopupModal("Open project",nullptr,ImGuiWindowFlags_AlwaysAutoResize)){
        ImGui::TextDisabled("Projects");
        for(const auto& file:ProjectManager::listProjects()){
            std::string path=std::string(ProjectManager::workspace)+"/"+file;
            if(ImGui::Selectable(file.c_str(),project.getProject().rootDir==path,ImGuiSelectableFlags_NoAutoClosePopups,{0,28})){
                ProjectManager next;
                if(next.openProject(path) && next.loadScene(next.getProject().activeScene,world,renderer.getSettings())){
                    project=std::move(next);adoptScene(world,renderer,project,lua);
                    pendingScene=Intent::None;ImGui::CloseCurrentPopup();
                }else fileError="Could not read the project or its startup scene";
            }
        }
        if(!fileError.empty())ImGui::TextWrapped("%s",fileError.c_str());
        ImGui::Separator();
        if(ImGui::Button("Cancel") || ImGui::IsKeyPressed(ImGuiKey_Escape,false)){
            pendingScene=Intent::None;ImGui::CloseCurrentPopup();
        }
        ImGui::EndPopup();
    }
    if(ImGui::IsPopupOpen("Scene file"))ImGui::SetNextWindowSize({width,0});
    if(ImGui::BeginPopupModal("Scene file",nullptr,ImGuiWindowFlags_AlwaysAutoResize|ImGuiWindowFlags_NoTitleBar)){
        bool create=pendingScene==Intent::NewProject,saveAs=pendingScene==Intent::SaveAs;
        ImGui::PushFont(strong,20);
        ImGui::TextUnformatted(create?"New project":saveAs?"Save scene as":"New scene");
        ImGui::PopFont();
        ImGui::Spacing();
        Studio::field("Name");
        if(ImGui::IsWindowAppearing())ImGui::SetKeyboardFocusHere();
        bool enter=ImGui::InputText("##name",modalInputBuf,sizeof(modalInputBuf),
                    ImGuiInputTextFlags_AutoSelectAll|ImGuiInputTextFlags_EnterReturnsTrue);
        ImGui::PopID();
        if(!saveAs){
            Studio::field("Template");
            const char* templates[]={"Empty","Material studio","Orbital station","Pickup run","Empty + current model library"};
            const auto& active=renderer.getSettings();
            const bool availableLibrary=!create && active.editableEnvironment && !active.environmentFile.empty();
            ImGui::Combo("##base",&startingTemplate,templates,availableLibrary?5:4);
            ImGui::PopID();
        }
        std::string file=modalInputBuf;
        if(!create && fs::u8path(file).extension()!=".fluxscene")file+=".fluxscene";
        auto folder=fs::u8path(create?ProjectManager::workspace:project.getScenesDir());
        bool ok=modalInputBuf[0] && available(folder,file);
        if(ok)ImGui::TextDisabled("%s",(folder/fs::u8path(file)).generic_u8string().c_str());
        else ImGui::TextWrapped("Choose an unused name without path separators");
        if(!fileError.empty())ImGui::TextWrapped("%s",fileError.c_str());
        ImGui::Spacing();ImGui::Separator();ImGui::Spacing();
        ImGui::BeginDisabled(!ok);
        bool accept=ImGui::Button(saveAs?"Save":"Create",{(ImGui::GetContentRegionAvail().x-8)*.5f,0});
        ImGui::EndDisabled();
        ImGui::SameLine();
        if(ImGui::Button("Cancel",{-1,0}) || ImGui::IsKeyPressed(ImGuiKey_Escape,false)){
            pendingScene=Intent::None;ImGui::CloseCurrentPopup();
        }else if(ok && (accept||enter)){
            bool done=false;
            if(saveAs){
                done=project.saveScene(file,world,renderer.getSettings());
                if(done){history.markSaved();notice("Scene saved");}
            }else{
                ProjectManager next=project;
                World fresh;
                RenderSettings s{};
                if(fresh.initialize() && (!create || next.createProject(file))){
                    s.assetRoot=next.getProject().rootDir+"/Assets";
                    if(startingTemplate==4)s.environmentFile=renderer.getSettings().environmentFile;
                    if(startScene(fresh,s,startingTemplate,next) && next.saveScene(create?"Main.fluxscene":file,fresh,s)){
                        world.restoreSnapshot(fresh.captureSnapshot());
                        renderer.getSettings()=s;project=std::move(next);done=true;
                        adoptScene(world,renderer,project,lua);
                    }
                }
            }
            if(done){pendingScene=Intent::None;ImGui::CloseCurrentPopup();}
            else fileError="Could not write this file";
        }
        ImGui::EndPopup();
    }
}
} // namespace Flux
