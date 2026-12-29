#include "editor/EditorUI.h"
#include "editor/StudioWidgets.h"
#include "editor/StudioIcons.h"
#include "renderer/EnvironmentRenderer.h"
#include "renderer/RenderSystem.h"
#include "renderer/Shader.h"
#include "scripting/LuaEngine.h"
#include "audio/AudioEngine.h"
#include "camera.h"

#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <windows.h>
#include <commdlg.h>
#include <shellapi.h>
#endif

#include <imgui.h>
#include <imgui_internal.h>
#include <imgui_impl_glfw.h>
#include <imgui_impl_opengl3.h>
#include <glm/gtc/matrix_transform.hpp>
#include <cstring>
#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <iostream>
#include <stdexcept>

namespace fs = std::filesystem;

namespace Flux {
using Studio::toLowerUtf8;
glm::vec3 EditorUI::movementInput()const{
    auto held=[](ImGuiKey key){return ImGui::IsKeyDown(key)?1.f:0.f;};
    return {held(ImGuiKey_D)-held(ImGuiKey_A),held(ImGuiKey_Space),held(ImGuiKey_W)-held(ImGuiKey_S)};
}

namespace {

#ifdef _WIN32
std::string wideToUtf8(const std::wstring& w) {
    if (w.empty()) return "";
    int n = WideCharToMultiByte(CP_UTF8, 0, w.c_str(), static_cast<int>(w.size()), nullptr, 0, nullptr, nullptr);
    if (n <= 0) return "";
    std::string out(n, '\0');
    WideCharToMultiByte(CP_UTF8, 0, w.c_str(), static_cast<int>(w.size()), &out[0], n, nullptr, nullptr);
    return out;
}

std::wstring utf8ToWide(const std::string& s) {
    if (s.empty()) return L"";
    int n = MultiByteToWideChar(CP_UTF8, 0, s.c_str(), static_cast<int>(s.size()), nullptr, 0);
    if (n <= 0) return L"";
    std::wstring out(n, L'\0');
    MultiByteToWideChar(CP_UTF8, 0, s.c_str(), static_cast<int>(s.size()), &out[0], n);
    return out;
}

std::string browseFileDialog(const wchar_t* filter, const wchar_t* title) {
    wchar_t buf[1024] = {};
    OPENFILENAMEW ofn{};
    ofn.lStructSize = sizeof(ofn);
    ofn.hwndOwner = GetActiveWindow();
    ofn.lpstrFilter = filter;
    ofn.lpstrFile = buf;
    ofn.nMaxFile = static_cast<DWORD>(sizeof(buf) / sizeof(wchar_t));
    ofn.lpstrTitle = title;
    ofn.Flags = OFN_FILEMUSTEXIST | OFN_PATHMUSTEXIST | OFN_NOCHANGEDIR;
    if (GetOpenFileNameW(&ofn)) {
        std::string res = wideToUtf8(buf);
        std::error_code ec;
        fs::path cwd = fs::current_path(ec);
        fs::path chosen = fs::u8path(res);
        if (!ec) {
            fs::path rel = fs::relative(chosen, cwd, ec);
            if (!ec && !rel.empty() && rel.u8string().rfind("..", 0) != 0) {
                std::string r = rel.generic_u8string();
                if (!r.empty()) return r;
            }
        }
        return chosen.generic_u8string();
    }
    return "";
}

void openInExplorer(const std::string& path) {
    std::error_code ec;
    fs::path p = fs::absolute(fs::u8path(path), ec);
    if (!fs::exists(p, ec)) return;
    ShellExecuteW(nullptr, L"open", p.wstring().c_str(), nullptr, nullptr, SW_SHOWNORMAL);
}
#else
std::string browseFileDialog(const wchar_t*, const wchar_t*) { return ""; }
void openInExplorer(const std::string&) {}
#endif

} // namespace

std::string EditorUI::browseProject(){
    auto file=browseFileDialog(L"Flux3D (project.fluxproj)\0project.fluxproj\0\0",L"Flux3D");
    if(file.empty())return {};
    std::error_code ec;
    auto folder=fs::u8path(file).parent_path();
    auto relative=fs::relative(folder,fs::current_path(),ec);
    return (ec || relative.empty()?folder:relative).generic_u8string();
}

static float distPointToSegment2D(ImVec2 p, ImVec2 a, ImVec2 b) {
    float vx = b.x - a.x, vy = b.y - a.y;
    float wx = p.x - a.x, wy = p.y - a.y;
    float c1 = vx * wx + vy * wy;
    if (c1 <= 0.0f) return std::hypot(p.x - a.x, p.y - a.y);
    float c2 = vx * vx + vy * vy;
    if (c2 <= c1) return std::hypot(p.x - b.x, p.y - b.y);
    float t = c1 / c2;
    return std::hypot(p.x - (a.x + t * vx), p.y - (a.y + t * vy));
}

void EditorUI::loadLayout() {
    if (!fs::exists(fs::u8path("Settings/editor_layout.fluxui"))) return;
    std::ifstream in(fs::u8path("Settings/editor_layout.fluxui"), std::ios::binary);
    std::string line;
    while (std::getline(in, line)) {
        if (!line.empty() && line.back() == '\r') line.pop_back();
        auto eq = line.find('=');
        if (eq == std::string::npos) continue;
        std::string k = line.substr(0, eq);
        std::string v = line.substr(eq + 1);
        try {
            if (k == "hierarchyW") hierarchyW = std::clamp(std::stof(v), 140.0f, 800.0f);
            else if (k == "inspectorW") inspectorW = std::clamp(std::stof(v), 180.0f, 800.0f);
            else if (k == "bottomH") bottomH = std::clamp(std::stof(v), 100.0f, 700.0f);
            else if (k == "uiScale") uiScale = std::clamp(std::stof(v), 0.75f, 1.50f);
            else if (k == "lastProject") savedProjectDir = v;
            else if(k=="pin" && v.size()<96)deck.pins.insert(v);
            else if(k=="hud")hud.load(v);
            else if(k=="hudStats")hud.stats=v=="1";
            else if(k=="hudModes")hud.modes=v=="1";
            else if(k=="hudCoordinates")hud.coordinates=v=="1";
            else if(k=="glass")glass.enabled=v=="1";
            else if(k=="keys" && v.size()==6 && std::all_of(v.begin(),v.end(),[](char c){return c>='A' && c<='Z';}) &&
                    std::unordered_set<char>(v.begin(),v.end()).size()==6)deck.keys=v;
        } catch (...) {}
    }
}

void EditorUI::saveLayout(const std::string& activeProjectDir) const {
    std::ofstream out(fs::u8path("Settings/editor_layout.fluxui"), std::ios::binary);
    if (!out.is_open()) return;
    out << "hierarchyW=" << hierarchyW << "\n";
    out << "inspectorW=" << inspectorW << "\n";
    out << "bottomH=" << bottomH << "\n";
    out << "uiScale=" << uiScale << "\n";
    out<<"hud="<<hud.save()<<"\nhudStats="<<hud.stats<<"\nhudModes="<<hud.modes
       <<"\nhudCoordinates="<<hud.coordinates<<"\nglass="<<glass.enabled<<"\nkeys="<<deck.keys<<'\n';
    for(auto& id:deck.pins)out<<"pin="<<id<<'\n';
    if (!activeProjectDir.empty()) {
        out << "lastProject=" << activeProjectDir << "\n";
    } else if (!savedProjectDir.empty()) {
        out << "lastProject=" << savedProjectDir << "\n";
    }
}

bool EditorUI::initialize(GLFWwindow* window) {
    IMGUI_CHECKVERSION();
    ImGui::CreateContext();

    ImGuiIO& io = ImGui::GetIO();
    io.ConfigFlags|=ImGuiConfigFlags_DockingEnable | ImGuiConfigFlags_NavEnableKeyboard;
    io.ConfigWindowsMoveFromTitleBarOnly=true;
    io.ConfigDockingTransparentPayload=true;
    io.IniFilename="Settings/flux_workspace.ini";
    const ImWchar* cyrillic = io.Fonts->GetGlyphRangesCyrillic();
    // Keep prose proportional. Pull all digits from the same monospaced
    // font as the code editor, including Dear ImGui's own numeric inputs.
    const char* monoPath=nullptr;
    for(const auto* path:{"fonts/JetBrainsMono-Regular.ttf","C:/Windows/Fonts/JetBrainsMono-Regular.ttf","C:/Windows/Fonts/CascadiaMono.ttf",
                          "C:/Windows/Fonts/consola.ttf","C:/Windows/Fonts/cour.ttf"}){
        if(fs::exists(path)){monoPath=path;break;}
    }
    static const ImWchar numbers[]={'0','9',0};
    auto face=[&](const char* path,bool monoDigits=true)->ImFont*{
        if(!fs::exists(path))return nullptr;
        ImFontConfig prose;
        if(monoDigits && monoPath)prose.GlyphExcludeRanges=numbers;
        auto* f=io.Fonts->AddFontFromFileTTF(path,16.f,&prose,cyrillic);
        if(monoDigits && monoPath && f){
            ImFontConfig digits;digits.MergeMode=true;
            io.Fonts->AddFontFromFileTTF(monoPath,16.f,&digits,numbers);
        }
        return f;
    };
    uiFont=face("fonts/Inter-Regular.ttf");
    if(!uiFont)uiFont=face("C:/Windows/Fonts/segoeui.ttf");
    if(!uiFont)uiFont=io.Fonts->AddFontDefault();
    strong=face("fonts/Inter-SemiBold.ttf");
    if(!strong)strong=face("C:/Windows/Fonts/seguisb.ttf");
    if(!strong)strong=uiFont;
    brandFont=face("fonts/Inter-SemiBold.ttf",false);
    if(!brandFont)brandFont=strong;
    codeFont=monoPath?io.Fonts->AddFontFromFileTTF(monoPath,15.f,nullptr,cyrillic):uiFont;
    Studio::mono=codeFont;
    ImGui_ImplGlfw_InitForOpenGL(window, true);
    ImGui_ImplOpenGL3_Init("#version 330");
    applyStudioTheme();
    loadLayout();
    if (fs::exists(fs::u8path("textures/icon.ico"))) {
        std::strncpy(buildIconBuf, "textures/icon.ico", sizeof(buildIconBuf) - 1);
    }


    initialized = true;
    return true;
}

void EditorUI::shutdown() {
    if (!initialized) return;
    ImGui_ImplOpenGL3_Shutdown();
    ImGui_ImplGlfw_Shutdown();
    glass.release();
    Studio::mono=nullptr;
    ImGui::DestroyContext();
    initialized = false;
}

void EditorUI::setStatusMessage(const std::string& msg, bool isError) {
    notice(msg.substr(0,msg.find('\n')));
    (void)isError;
}

void EditorUI::pushUndo(const World& world){history.structural(world);}
void EditorUI::performUndo(World& world,RenderSystem& renderer,LuaEngine& lua,bool redo){
    if(!history.exchange(world,renderer,lua,redo))return;
    if(!world.findById(selectedObjectId))selectedObjectId=0;
    notice(redo?"Redid change":"Undid change");
}

void EditorUI::openScriptInEditor(const std::string& fileName, ProjectManager& project, LuaEngine& lua) {
    scriptEditor.openLua(fileName,project,lua);
    maxScene=false;
    ImGui::SetWindowFocus("Lua");
}

void EditorUI::renderTexturePicker(const char* label, std::string& path, ProjectManager& project) {
    Studio::field(label);
    auto name=path.empty()?std::string("None"):fs::u8path(path).filename().u8string();
    auto w=ImGui::GetContentRegionAvail().x;
    ImGui::SetNextItemWidth(std::max(52.f,w-39));
    if(ImGui::BeginCombo("##asset",name.c_str())){
        if(ImGui::Selectable("None",path.empty()))path.clear();
        auto folder=[&](const std::string& root,const std::string& title){
            std::error_code ec;
            if(!fs::is_directory(fs::u8path(root),ec))return;
            std::vector<std::string> files;
            for(auto& entry:fs::directory_iterator(fs::u8path(root),ec))
                if(entry.is_regular_file(ec))files.push_back(entry.path().filename().u8string());
            if(files.empty())return;
            std::sort(files.begin(),files.end());
            ImGui::SeparatorText(title.c_str());
            ImGui::PushID(root.c_str());
            for(auto& f:files)if(ImGui::Selectable(f.c_str(),path==root+"/"+f))path=root+"/"+f;
            ImGui::PopID();
        };
        folder(project.getTexturesDir(),"Project");
        folder("textures","Built-in");
        ImGui::EndCombo();
    }
    if(!path.empty() && ImGui::IsItemHovered())ImGui::SetTooltip("%s",path.c_str());
    if(ImGui::BeginDragDropTarget()){
        if(auto* payload=ImGui::AcceptDragDropPayload("FLUX_ASSET_TEX"))path=static_cast<const char*>(payload->Data);
        ImGui::EndDragDropTarget();
    }
    ImGui::SameLine(0,5);
    if(ImGui::Button("...",{34,0})){
        auto picked=browseFileDialog(L"Images\0*.png;*.jpg;*.jpeg;*.tga;*.bmp\0All Files\0*.*\0",L"Select texture");
        std::string error;
        if(!picked.empty() && !project.importAsset(picked,ProjectManager::AssetKind::Texture,path,error))notice(error);
    }
    ImGui::SetItemTooltip("Browse for a texture");
    ImGui::PopID();
}
void EditorUI::graphField(SceneObject& item,ProjectManager& project,RenderSystem& renderer){
    auto& file=item.mesh.materialGraph;
    Studio::field("Shader graph");
    auto name=file.empty()?std::string("Standard"):fs::u8path(file).stem().u8string();
    if(ImGui::BeginCombo("##material",name.c_str())){
        if(ImGui::Selectable("Standard",file.empty()))file.clear();
        for(auto& path:project.listAssets("Materials"))if(MaterialGraph::validFile(path)){
            if(ImGui::Selectable(fs::u8path(path).stem().u8string().c_str(),file==path)){
                file=path;
                renderer.invalidateMaterial(file);
            }
        }
        ImGui::EndCombo();
    }
    if(ImGui::BeginDragDropTarget()){
        if(auto* payload=ImGui::AcceptDragDropPayload("FLUX_MATERIAL"))file=static_cast<const char*>(payload->Data);
        ImGui::EndDragDropTarget();
    }
    ImGui::PopID();
    if(file.empty()){
        if(ImGui::Button("Create shader graph",{-1,0}))graphEditor.createFrom(item);
    }else{
        float w=ImGui::GetContentRegionAvail().x;
        if(ImGui::Button("Edit graph",{std::max(92.f,w-90),0}))graphEditor.open(file);
        ImGui::SameLine();
        if(ImGui::Button("Unlink",{-1,0}))file.clear();
    }
}

void EditorUI::processEditorHotkeys(World& world, ProjectManager& project, RenderSystem& renderer, LuaEngine& lua, Camera& camera, bool isPlaying) {
    ImGuiIO& io = ImGui::GetIO();
    if(deck.listening>=0)return;
    if(!isPlaying && io.KeyCtrl && ImGui::IsKeyPressed(ImGuiKey_K,false) &&
        !ImGui::IsPopupOpen(nullptr,ImGuiPopupFlags_AnyPopupId|ImGuiPopupFlags_AnyPopupLevel)){showCommands=true;return;}
    if (io.WantTextInput || isPlaying || scriptEditor.focused() || shaderEditor.focused() || graphEditor.focused() ||
        ImGui::IsPopupOpen(nullptr,ImGuiPopupFlags_AnyPopupId|ImGuiPopupFlags_AnyPopupLevel))return;

    if(io.KeyCtrl && ImGui::IsKeyPressed(ImGuiKey_S,false)){
        if(io.KeyShift)requestScene(Intent::SaveAs);
        else saveProject(world,renderer,project,lua);
    }
    if(io.KeyCtrl && ImGui::IsKeyPressed(ImGuiKey_N,false))requestScene(Intent::NewScene);
    if(io.KeyCtrl && ImGui::IsKeyPressed(ImGuiKey_O,false))requestScene(Intent::OpenProject);
    if(io.KeyCtrl && ImGui::IsKeyPressed(ImGuiKey_Z,false))performUndo(world,renderer,lua,io.KeyShift);
    if(io.KeyCtrl && ImGui::IsKeyPressed(ImGuiKey_Y,false))performUndo(world,renderer,lua,true);
    if(io.KeyShift && ImGui::IsKeyPressed(ImGuiKey_Space,false))maxScene=!maxScene;
    if(ImGui::IsMouseDown(1))return;
    auto bound=[&](int i){
        return !io.KeyCtrl && !io.KeyAlt && !io.KeySuper && !io.KeyShift &&
            ImGui::IsKeyPressed(ImGuiKey(ImGuiKey_A+(deck.keys[i]-'A')),false);
    };
    if(bound(4))snap=!snap;
    if(bound(5))renderer.getSettings().showEditorGrid=!renderer.getSettings().showEditorGrid;
    for(int i=0;i<3;i++)if(bound(i) || ImGui::IsKeyPressed(ImGuiKey(ImGuiKey_1+i),false))gizmoMode=GizmoMode(i);

    if (selectionType == HierarchySelection::SceneObject && selectedObjectId != 0) {
        if (ImGui::IsKeyPressed(ImGuiKey_F2, false)) {
            if (SceneObject* o = world.findById(selectedObjectId)) {
                renamingObjectId = o->id;
                std::strncpy(renameBuf, o->name.c_str(), sizeof(renameBuf) - 1);
                focusRenameInput = true;
            }
        }
        if (bound(3)) {
            if (world.findById(selectedObjectId)) {
                frameObject(world,camera,selectedObjectId);
            }
        }
        if (io.KeyCtrl && ImGui::IsKeyPressed(ImGuiKey_D, false)) {
            pushUndo(world);
            if (auto* copy = world.duplicateObject(selectedObjectId)) {
                if(copy->mesh.shape>=ObjectShape::SetPiece)world.setObjectPosition(copy,copy->position+glm::vec3(.6f,0,0));
                choose(copy->id);
            }
        }
        if (ImGui::IsKeyPressed(ImGuiKey_Delete, false)) {
            pushUndo(world);
            world.deleteObject(selectedObjectId);
            selectedObjectId = 0;
        }
    }
}

void EditorUI::render(World& world, RenderSystem& renderer, LuaEngine& lua, ProjectManager& project,
                      Camera& camera, int winWidth, int winHeight, bool& showUI, bool& isPlaying) {
    currentProject = &project;
    const auto& environment = renderer.getSettings().environmentFile;
    if (shownEnvironment != environment) {
        selectedObjectId = 0;
        if (!environment.empty()) {
            selectionType = HierarchySelection::Atmosphere;
        }
        shownEnvironment = environment;
    }
    ImGui_ImplOpenGL3_NewFrame();
    ImGui_ImplGlfw_NewFrame();
    if(!ImGui::GetIO().IniFilename)ImGui::GetIO().DeltaTime=1.f/60.f;
    if(preview=="TestControls")testControls(renderer);
    if(preview=="TestPlay")testPlayback(world,isPlaying);
    if((preview=="TestSelection" || preview=="TestMaterial") && ++testFrame==6){
        auto* cube=world.createObject("Sample",ObjectShape::Box,camera.Position+camera.Front*2.7f,glm::vec3(.76f));
        cube->mesh.albedo={.64f,.12f,.023f};
        testCube=cube->id;
        choose(preview=="TestSelection"?testCube:0);
    }
    if(preview=="TestMaterial"){
        auto& io=ImGui::GetIO();
        io.ConfigInputTrickleEventQueue=false;
        if(testFrame>=10 && testFrame<=18){
            float t=std::clamp(float(testFrame-12)*.25f,0.f,1.f);
            auto p=glm::mix(testSwatch,viewportImageMin+.5f*glm::vec2(viewportSize),t);
            io.AddMousePosEvent(p.x,p.y);
            if(testFrame==11)io.AddMouseButtonEvent(0,true);
            if(testFrame==18)io.AddMouseButtonEvent(0,false);
        }
        if(testFrame==21){
            auto* o=world.findById(testCube);
            if(!o || selectedObjectId!=testCube || testMaterial.empty() || o->mesh.materialOverride!=testMaterial)
                throw std::runtime_error("Material drop missed the new cube");
            std::cout<<"[OK] Dropped "<<testMaterial<<" on "<<o->name<<" in viewport"<<std::endl;
        }
    }
    ImGui::NewFrame();

    viewportHovered = false;
    wantTextInput = ImGui::GetIO().WantTextInput || deck.listening>=0;

    if (showUI && winWidth > 0 && winHeight > 0) {
        ImGui::GetIO().FontGlobalScale = uiScale;
        if(codeProject!=project.getProject().rootDir){
            if(!codeProject.empty()){scriptEditor.reset();shaderEditor.reset();graphEditor.reset(renderer);}
            codeProject=project.getProject().rootDir;
        }
        processEditorHotkeys(world, project, renderer, lua, camera, isPlaying);
        scriptEditor.beginFrame();shaderEditor.beginFrame();graphEditor.beginFrame();
        glass.begin(renderer.getViewportTexture(),viewportImageMin,viewportSize);
        renderMenuBar(world, renderer, lua, project, camera,isPlaying);

        workspace(world,renderer,lua,project,camera,winWidth,winHeight,isPlaying);
        if(preview=="TestMaterial" && testFrame==6)ImGui::SetWindowFocus("Materials");
        wantTextInput |= scriptEditor.focused() || shaderEditor.focused() || graphEditor.focused();
        renderModals(project, world, renderer, lua);
        helpDialog();
        if(sceneViewPending){
            project.initialView(camera,renderer.getSettings());
            sceneViewPending=false;renderer.resetHistory();
        }
    }

    ImGui::Render();
    ImGui_ImplOpenGL3_RenderDrawData(ImGui::GetDrawData());
}

void EditorUI::renderMenuBar(World& world, RenderSystem& renderer, LuaEngine& lua, ProjectManager& project, Camera& camera,bool& play) {
    ImGui::PushStyleVar(ImGuiStyleVar_FramePadding,{8,14});
    bool menu=ImGui::BeginMainMenuBar();
    ImGui::PopStyleVar();
    if (menu) {
        menuHeight=ImGui::GetWindowHeight();
        menuBrand();
        ImGui::BeginDisabled(play);
        if (ImGui::BeginMenu("File")) {
            if(ImGui::MenuItem("New project"))requestScene(Intent::NewProject);
            if(ImGui::MenuItem("Open project","Ctrl+O"))requestScene(Intent::OpenProject);
            ImGui::Separator();
            if(ImGui::MenuItem("New scene","Ctrl+N"))requestScene(Intent::NewScene);
            if(ImGui::BeginMenu("Open scene")){
                for(auto& path:project.listAssets("Scenes"))
                    if(fs::u8path(path).extension()==".fluxscene" &&
                       ImGui::MenuItem(path.c_str(),nullptr,path==project.getProject().activeScene))
                        requestScene(Intent::OpenScene,path);
                ImGui::EndMenu();
            }
            if(ImGui::MenuItem("New orbital scene"))requestScene(Intent::Example);
            ImGui::Separator();
            if(ImGui::MenuItem("Save scene","Ctrl+S"))saveProject(world,renderer,project,lua);
            if(ImGui::MenuItem("Save scene as","Ctrl+Shift+S"))requestScene(Intent::SaveAs);
            if(ImGui::MenuItem("Reload scene"))requestScene(Intent::Reload);
            ImGui::Separator();
            if (ImGui::MenuItem("Open project folder")) {
                openInExplorer(project.getProject().rootDir);
            }
            if (ImGui::MenuItem("Open builds folder")) {
                std::error_code ec;
                fs::create_directories(fs::u8path(project.getBuildsDir()), ec);
                openInExplorer(project.getBuildsDir());
            }
            ImGui::Separator();
            if (ImGui::MenuItem("Build game")) {
                buildDialog(project);
            }
            ImGui::EndMenu();
        }
        if (ImGui::BeginMenu("Edit")) {
            if(ImGui::MenuItem("Undo","Ctrl+Z",false,history.canUndo()))performUndo(world,renderer,lua);
            if(ImGui::MenuItem("Redo","Ctrl+Y",false,history.canRedo()))performUndo(world,renderer,lua,true);
            if (ImGui::MenuItem("Duplicate", "Ctrl+D", false, selectedObjectId != 0)) {
                pushUndo(world);
                if (auto* c = world.duplicateObject(selectedObjectId)) selectedObjectId = c->id;
            }
            if (ImGui::MenuItem("Delete", "Del", false, selectedObjectId != 0)) {
                pushUndo(world);
                world.deleteObject(selectedObjectId);
                selectedObjectId = 0;
            }
            ImGui::EndMenu();
        }
        if (ImGui::BeginMenu("Object")) {
            glm::vec3 spawnPos = camera.Position + camera.Front * 4.5f;
            auto addSimple = [&](const char* name, ObjectShape shp, const glm::vec3& sc) {
                pushUndo(world);
                auto* o = world.createObject(name, shp, spawnPos, sc);
                selectionType = HierarchySelection::SceneObject;
                selectedObjectId = o->id;
            };
            if (ImGui::MenuItem("Create Empty")) addSimple("Empty", ObjectShape::Empty, glm::vec3(1.0f));
            if (ImGui::MenuItem("Cube")) addSimple("Cube", ObjectShape::Box, glm::vec3(1.0f));
            if (ImGui::MenuItem("Sphere")) addSimple("Sphere", ObjectShape::Sphere, glm::vec3(1.0f));
            if (ImGui::MenuItem("Plane")) {
                addSimple("Plane", ObjectShape::Plane, glm::vec3(10.0f, 1.0f, 10.0f));
                if (SceneObject* o = world.findById(selectedObjectId)) world.enablePhysics(*o, 0.0f);
            }
            if (ImGui::MenuItem("Cylinder")) addSimple("Cylinder", ObjectShape::Cylinder, glm::vec3(1.0f));
            ImGui::Separator();
            if (ImGui::MenuItem("Point Light")) {
                pushUndo(world);
                auto* o = world.createObject("PointLight", ObjectShape::Empty, spawnPos, glm::vec3(1.0f));
                o->light.enabled = true;
                o->light.type = LightType::Point;
                selectionType = HierarchySelection::SceneObject;
                selectedObjectId = o->id;
            }
            if (ImGui::MenuItem("Spot Light")) {
                pushUndo(world);
                auto* o = world.createObject("SpotLight", ObjectShape::Empty, spawnPos, glm::vec3(1.0f));
                o->light.enabled = true;
                o->light.type = LightType::Spot;
                selectionType = HierarchySelection::SceneObject;
                selectedObjectId = o->id;
            }
            ImGui::Separator();
            if (ImGui::MenuItem("Camera")) {
                pushUndo(world);
                auto* o = world.createObject("MainCamera", ObjectShape::Empty, spawnPos, glm::vec3(1.0f));
                o->camera.enabled = true;
                o->camera.isMainCamera = true;
                selectionType = HierarchySelection::SceneObject;
                selectedObjectId = o->id;
            }
            if (ImGui::MenuItem("Player (Character + Camera)")) {
                pushUndo(world);
                auto* player = world.createObject("Player", ObjectShape::Cylinder, glm::vec3(0.0f, 3.0f, 6.0f), glm::vec3(0.7f, 1.8f, 0.7f));
                player->mesh.enabled = false;
                world.enableCharacterController(*player);
                auto* camObj = world.createObject("PlayerCamera", ObjectShape::Empty, glm::vec3(0.0f, 0.7f, 0.0f), glm::vec3(1.0f), player->id);
                camObj->camera.enabled = true;
                camObj->camera.isMainCamera = true;
                selectionType = HierarchySelection::SceneObject;
                selectedObjectId = player->id;
            }
            ImGui::Separator();
            if (ImGui::MenuItem("Import 3D Model (Assimp)...")) {
                modalInputBuf[0]=0;
                openImportModelModal = true;
            }
            ImGui::EndMenu();
        }
        if (ImGui::BeginMenu("Scripts")) {
            if (ImGui::MenuItem("Reload All Object Scripts")) {
                lua.resetObjectScripts();
                lua.appendLog("[Lua] Object scripts reloaded.");
            }
            if (ImGui::MenuItem("Reload Shaders (F5)")) {
                std::string err;
                if (renderer.reloadAllShaders(&err)) setStatusMessage("Reloaded all shaders.", false);
                else setStatusMessage(err, true);
            }
            ImGui::EndMenu();
        }
        menuWindows(renderer,project);
        ImGui::EndDisabled();
        renderToolbar(world,project,renderer,lua,camera,int(ImGui::GetWindowWidth()),0,play);
        ImGui::EndMainMenuBar();
    }
}

void EditorUI::choose(int id) {
    deck.tab=0;
    pickFocus=false;
    selectedObjectId = revealObject = id;
    selectionType = HierarchySelection::SceneObject;
}

void EditorUI::renderHierarchyNode(World& world, ProjectManager& project, LuaEngine& lua, Camera& camera, int objId) {
    SceneObject* obj = world.findById(objId);
    if (!obj) return;
    if (*hierarchySearch && !filterMatches.count(objId)) return;
    static const std::vector<int> empty;
    const auto found = childrenByParent.find(objId);
    const auto& children = found==childrenByParent.end()?empty:found->second;

    // Drop slot BEFORE node for reordering (compact 2px gap)
    ImGui::PushStyleVar(ImGuiStyleVar_ItemSpacing, ImVec2(8, 0));
    ImGui::PushID(objId * 1000 + 1);
    ImGui::InvisibleButton("##reorder_before", ImVec2(-1.0f, 4.0f));
    if (ImGui::BeginDragDropTarget()) {
        if (const ImGuiPayload* payload = ImGui::AcceptDragDropPayload("FLUX_HIER_OBJ")) {
            int draggedId = *static_cast<const int*>(payload->Data);
            if (draggedId != objId) {
                pushUndo(world);
                world.reorderObject(draggedId, objId, false);
                obj=world.findById(objId);
            }
        }
        ImGui::EndDragDropTarget();
    }
    ImGui::PopID();
    ImGui::PopStyleVar();

    if (renamingObjectId == objId) {
        ImGui::SetNextItemWidth(-1.0f);
        if (focusRenameInput) {
            ImGui::SetKeyboardFocusHere();
            focusRenameInput = false;
        }
        if (ImGui::InputText("##inline_rename", renameBuf, sizeof(renameBuf),
                ImGuiInputTextFlags_EnterReturnsTrue | ImGuiInputTextFlags_AutoSelectAll)) {
            if (renameBuf[0] != '\0') {
                pushUndo(world);
                obj->name = renameBuf;
            }
            renamingObjectId = 0;
        } else if (ImGui::IsKeyPressed(ImGuiKey_Escape, false) || (!ImGui::IsItemActive() && ImGui::IsMouseClicked(0))) {
            renamingObjectId = 0;
        }
        return;
    }

    ImGuiTreeNodeFlags nodeFlags = ImGuiTreeNodeFlags_OpenOnArrow | ImGuiTreeNodeFlags_FramePadding | ImGuiTreeNodeFlags_SpanAvailWidth;
    if (world.getObjects().size()<200) nodeFlags|=ImGuiTreeNodeFlags_DefaultOpen;
    if (!children.empty() && (*hierarchySearch || (revealObject && world.isDescendant(revealObject,objId))))
        ImGui::SetNextItemOpen(true);
    if (children.empty()) nodeFlags |= ImGuiTreeNodeFlags_Leaf | ImGuiTreeNodeFlags_NoTreePushOnOpen;
    if (selectionType == HierarchySelection::SceneObject && selectedObjectId == objId) {
        nodeFlags |= ImGuiTreeNodeFlags_Selected;
    }

    std::string label = "       "+obj->name;
    if (obj->character.enabled) label += " [Player]";
    else if (obj->camera.enabled) label += " [Cam]";
    else if (obj->light.enabled) label += " [Light]";
    else if (obj->mesh.enabled && obj->mesh.shape == ObjectShape::CustomModel) label += " [Model]";
    if (obj->script.enabled) label += " [Lua]";

    bool globActive = world.isGloballyActive(objId);
    if (!globActive) ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(0.52f, 0.55f, 0.60f, 0.60f));
    bool opened = ImGui::TreeNodeEx(reinterpret_cast<void*>(static_cast<intptr_t>(objId)), nodeFlags, "%s", label.c_str());
    folderIcon(*obj,int(children.size()));
    if (objId==revealObject) { if(!ImGui::IsItemVisible())ImGui::SetScrollHereY(.45f); revealObject=0; }
    if (!globActive) ImGui::PopStyleColor();

    if (ImGui::IsItemClicked()) {
        deck.tab=0;
        selectionType = HierarchySelection::SceneObject;
        selectedObjectId = objId;
    }
    if (ImGui::IsItemHovered() && ImGui::IsMouseDoubleClicked(0)) {
        frameObject(world,camera,objId);
    }

    // Drag Source
    if (ImGui::BeginDragDropSource(ImGuiDragDropFlags_SourceAllowNullID)) {
        ImGui::SetDragDropPayload("FLUX_HIER_OBJ", &objId, sizeof(int));
        ImGui::Text("Move: %s", obj->name.c_str());
        ImGui::EndDragDropSource();
    }

    // Drop Target ON node (reparent OR attach script/texture from Project!)
    if (ImGui::BeginDragDropTarget()) {
        if(obj->mesh.enabled)if(auto* payload=ImGui::AcceptDragDropPayload("FLUX_PBR"))
            applySurface(*obj,static_cast<const char*>(payload->Data));
        if(obj->mesh.enabled)if(auto* payload=ImGui::AcceptDragDropPayload("FLUX_MATERIAL")){
            history.edit(History::Properties(*obj));
            obj->mesh.materialGraph=static_cast<const char*>(payload->Data);
            history.finish();choose(obj->id);
            notice("Assigned material");
        }
        if (const ImGuiPayload* payload = ImGui::AcceptDragDropPayload("FLUX_HIER_OBJ")) {
            int draggedId = *static_cast<const int*>(payload->Data);
            if (draggedId != objId && !world.isDescendant(objId, draggedId)) {
                pushUndo(world);
                world.setParent(draggedId, objId);
            }
        }
        if (const ImGuiPayload* payload = ImGui::AcceptDragDropPayload("FLUX_ASSET_SCRIPT")) {
            std::string scriptName(static_cast<const char*>(payload->Data));
            pushUndo(world);
            obj->script.enabled = true;
            obj->script.scriptPath = fs::u8path(scriptName).filename().u8string();
            obj->script.started = false;
            lua.appendLog("[Hierarchy] Attached '" + scriptName + "' to " + obj->name);
        }
        if (const ImGuiPayload* payload = ImGui::AcceptDragDropPayload("FLUX_ASSET_TEX")) {
            std::string texPath(static_cast<const char*>(payload->Data));
            pushUndo(world);
            obj->mesh.enabled = true;
            obj->mesh.texturePath = texPath;
            lua.appendLog("[Hierarchy] Applied texture '" + texPath + "' to " + obj->name);
        }
        ImGui::EndDragDropTarget();
    }

    if (ImGui::BeginPopupContextItem()) {
        if (ImGui::MenuItem(obj->active ? "Deactivate Object" : "Activate Object")) {
            pushUndo(world);
            world.setObjectActive(obj,!obj->active);
        }
        if (ImGui::MenuItem("Rename", "F2")) {
            renamingObjectId = objId;
            std::strncpy(renameBuf, obj->name.c_str(), sizeof(renameBuf) - 1);
            focusRenameInput = true;
        }
        if (ImGui::MenuItem("Create Child Cube")) {
            pushUndo(world);
            auto* child = world.createObject(obj->name + "_Child", ObjectShape::Box, glm::vec3(0.0f, 1.5f, 0.0f), glm::vec3(0.7f), objId);
            selectionType = HierarchySelection::SceneObject;
            selectedObjectId = child->id;
            obj=world.findById(objId);
        }
        if (ImGui::MenuItem("Duplicate", "Ctrl+D")) {
            pushUndo(world);
            if (auto* copy = world.duplicateObject(objId)) {
                selectionType = HierarchySelection::SceneObject;
                selectedObjectId = copy->id;
                obj=world.findById(objId);
            }
        }
        if (obj->parentId != 0 && ImGui::MenuItem("Unparent (Move to Root)")) {
            pushUndo(world);
            world.setParent(objId, 0);
        }
        if (ImGui::MenuItem("Focus Camera", "F")) {
            glm::vec3 wp = world.getWorldPosition(objId);
            camera.Position = wp - camera.Front * 6.0f;
        }
        if (ImGui::MenuItem("Save as Prefab...")) {
            prefabTargetObjId = objId;
            std::strncpy(prefabNameBuf, (obj->name + ".fluxprefab").c_str(), sizeof(prefabNameBuf) - 1);
            openSavePrefabModal = true;
        }
        ImGui::Separator();
        if (ImGui::MenuItem("Delete", "Del")) {
            pushUndo(world);
            world.deleteObject(objId);
            if(!world.findById(selectedObjectId))choose(0);
            ImGui::EndPopup();
            if (!children.empty() && opened) ImGui::TreePop();
            return;
        }
        ImGui::EndPopup();
    }

    if (!children.empty() && opened) {
        for (int childId : children) renderHierarchyNode(world, project, lua, camera, childId);
        ImGui::TreePop();
    }
}

void EditorUI::renderHierarchy(World& world, ProjectManager& project, LuaEngine& lua, Camera& camera,
                               RenderSystem& renderer, float topY, float leftH) {
    if(!ImGui::Begin("Hierarchy",nullptr,ImGuiWindowFlags_NoCollapse)){ImGui::End();return;}
    glass.floatingPanel();
    hierarchyHeading(project);
    if (ImGui::Button("+",{28,0})) ImGui::OpenPopup("HierCreatePopup");
    if(ImGui::IsItemHovered())ImGui::SetTooltip("Create object");
    ImGui::SameLine();
    float searchW = std::max(60.0f, ImGui::GetContentRegionAvail().x - (hierarchySearch[0]?36.f:0.f));
    ImGui::SetNextItemWidth(searchW);
    ImGui::InputTextWithHint("##HierSearch", "Search hierarchy", hierarchySearch, sizeof(hierarchySearch),
        ImGuiInputTextFlags_EscapeClearsAll);
    if(hierarchySearch[0]){
        ImGui::SameLine();
        if (ImGui::Button("x",{28,0})) hierarchySearch[0] = '\0';
    }

    if (ImGui::BeginPopup("HierCreatePopup")) {
        glm::vec3 sp = camera.Position + camera.Front * 4.5f;
        auto addObj = [&](const char* n, ObjectShape s, glm::vec3 sc) {
            pushUndo(world);
            auto* o = world.createObject(n, s, sp, sc);
            selectionType = HierarchySelection::SceneObject;
            selectedObjectId = o->id;
        };
        if (ImGui::MenuItem("Empty")) addObj("Empty", ObjectShape::Empty, glm::vec3(1.0f));
        if (ImGui::MenuItem("Cube")) addObj("Cube", ObjectShape::Box, glm::vec3(1.0f));
        if (ImGui::MenuItem("Sphere")) addObj("Sphere", ObjectShape::Sphere, glm::vec3(1.0f));
        if (ImGui::MenuItem("Plane")) {
            addObj("Plane", ObjectShape::Plane, glm::vec3(10.0f, 1.0f, 10.0f));
            if (SceneObject* o = world.findById(selectedObjectId)) world.enablePhysics(*o, 0.0f);
        }
        if (ImGui::MenuItem("Cylinder")) addObj("Cylinder", ObjectShape::Cylinder, glm::vec3(1.0f));
        if (ImGui::BeginMenu("Physics & SoftBody")) {
            auto ensureGravity = [&]() {
                if (glm::length(world.getGravity()) < 0.01f) {
                    world.setGravity(glm::vec3(0.0f, -9.81f, 0.0f));
                    lua.appendLog("[Physics] Enabled Earth Gravity (-9.81).");
                }
            };
            if (ImGui::MenuItem("Jelly Cube (Realistic SoftBody)")) {
                pushUndo(world);
                ensureGravity();
                auto* j = world.spawnJelly(sp, false, 1.6f);
                selectionType = HierarchySelection::SceneObject;
                selectedObjectId = j->id;
            }
            if (ImGui::MenuItem("Jelly Sphere (Pressure Blob)")) {
                pushUndo(world);
                ensureGravity();
                auto* j = world.spawnJelly(sp, true, 1.6f);
                selectionType = HierarchySelection::SceneObject;
                selectedObjectId = j->id;
            }
            if (ImGui::MenuItem("Cloth Sheet (Curtain)")) {
                pushUndo(world);
                ensureGravity();
                auto* c = world.spawnCloth(sp, false);
                selectionType = HierarchySelection::SceneObject;
                selectedObjectId = c->id;
            }
            if (ImGui::MenuItem("Physics Trampoline")) {
                pushUndo(world);
                ensureGravity();
                auto* c = world.spawnCloth(sp, true);
                selectionType = HierarchySelection::SceneObject;
                selectedObjectId = c->id;
            }
            if (ImGui::MenuItem("Hanging Rope")) {
                pushUndo(world);
                ensureGravity();
                auto* r = world.spawnRope(sp, 3.5f);
                selectionType = HierarchySelection::SceneObject;
                selectedObjectId = r->id;
            }
            ImGui::Separator();
            if (ImGui::MenuItem("Crate Tower (6x Physics)")) {
                pushUndo(world);
                ensureGravity();
                int rows = 3;
                int lastId = selectedObjectId;
                for (int r = 0; r < rows; ++r) {
                    int cols = rows - r;
                    for (int c = 0; c < cols; ++c) {
                        glm::vec3 bPos = sp + glm::vec3((c - (cols - 1) * 0.5f) * 1.05f, r * 1.02f + 0.5f, 0.0f);
                        auto* box = world.createObject("Crate_" + std::to_string(r) + "_" + std::to_string(c), ObjectShape::Box, bPos, glm::vec3(1.0f));
                        box->mesh.albedo = glm::vec3(0.80f, 0.58f, 0.34f);
                        if (fs::exists(fs::u8path("textures/wooden_container.jpg"))) box->mesh.texturePath = "textures/wooden_container.jpg";
                        world.enablePhysics(*box, 2.0f);
                        lastId = box->id;
                    }
                }
                selectionType = HierarchySelection::SceneObject;
                selectedObjectId = lastId;
            }
            if (ImGui::MenuItem("Domino Row (6x)")) {
                pushUndo(world);
                ensureGravity();
                int lastId = selectedObjectId;
                for (int i = 0; i < 6; ++i) {
                    glm::vec3 dPos = sp + glm::vec3(0.0f, 1.0f, (i - 2.5f) * 1.05f);
                    auto* dom = world.createObject("Domino_" + std::to_string(i + 1), ObjectShape::Box, dPos, glm::vec3(0.85f, 2.0f, 0.22f));
                    dom->mesh.albedo = glm::vec3(0.88f, 0.88f, 0.92f);
                    world.enablePhysics(*dom, 1.8f);
                    lastId = dom->id;
                }
                selectionType = HierarchySelection::SceneObject;
                selectedObjectId = lastId;
            }
            if (ImGui::MenuItem("Ragdoll Character")) {
                pushUndo(world);
                ensureGravity();
                auto* rd = world.spawnRagdoll(sp);
                selectionType = HierarchySelection::SceneObject;
                selectedObjectId = rd->id;
            }
            ImGui::Separator();
            auto addFF = [&](const char* name, ForceFieldType t, float str) {
                pushUndo(world);
                auto* ff = world.createObject(name, ObjectShape::Empty, sp, glm::vec3(1.0f));
                ff->forceField.enabled = true;
                ff->forceField.type = t;
                ff->forceField.strength = str;
                ff->forceField.radius = 8.0f;
                selectionType = HierarchySelection::SceneObject;
                selectedObjectId = ff->id;
            };
            if (ImGui::MenuItem("Force Field: Vortex"))   addFF("ForceField_Vortex", ForceFieldType::Vortex, 22.0f);
            if (ImGui::MenuItem("Force Field: Wind"))     addFF("ForceField_Wind", ForceFieldType::DirectionalWind, 18.0f);
            if (ImGui::MenuItem("Force Field: Magnet"))   addFF("ForceField_Magnet", ForceFieldType::RadialAttract, 20.0f);
            if (ImGui::MenuItem("Force Field: Repulsor")) addFF("ForceField_Repel", ForceFieldType::RadialRepel, 24.0f);
            ImGui::EndMenu();
        }
        if (ImGui::MenuItem("Ragdoll Character")) {
            pushUndo(world);
            if (glm::length(world.getGravity()) < 0.01f) {
                world.setGravity(glm::vec3(0.0f, -9.81f, 0.0f));
                lua.appendLog("[Physics] Enabled Earth Gravity (-9.81) for Ragdoll.");
            }
            auto* rd = world.spawnRagdoll(sp);
            selectionType = HierarchySelection::SceneObject;
            selectedObjectId = rd->id;
            lua.appendLog("[Spawn] Spawned dynamic physics Ragdoll.");
        }
        ImGui::Separator();
        if (ImGui::MenuItem("Point Light")) {
            pushUndo(world);
            auto* o = world.createObject("PointLight", ObjectShape::Empty, sp, glm::vec3(1.0f));
            o->light.enabled = true;
            selectionType = HierarchySelection::SceneObject;
            selectedObjectId = o->id;
        }
        if (ImGui::MenuItem("Camera")) {
            pushUndo(world);
            auto* o = world.createObject("MainCamera", ObjectShape::Empty, sp, glm::vec3(1.0f));
            o->camera.enabled = true;
            selectionType = HierarchySelection::SceneObject;
            selectedObjectId = o->id;
        }
        ImGui::Separator();
        if (ImGui::BeginMenu("Game UI (Custom Renderer)")) {
            auto addUI = [&](const char* name, UIElementType t, const char* txt, glm::vec2 pos, glm::vec2 sz) {
                pushUndo(world);
                auto* o = world.createObject(name, ObjectShape::Empty, glm::vec3(0.0f), glm::vec3(1.0f));
                o->ui.enabled = true;
                o->ui.type = t;
                o->ui.text = txt;
                o->ui.pos = pos;
                o->ui.size = sz;
                if (t == UIElementType::Text) o->ui.textAlign = UITextAlign::Left;
                selectionType = HierarchySelection::SceneObject;
                selectedObjectId = o->id;
            };
            if (ImGui::MenuItem("UI Text"))         addUI("UI_Text", UIElementType::Text, "Sample Text", glm::vec2(30, 30), glm::vec2(200, 40));
            if (ImGui::MenuItem("UI Panel"))        addUI("UI_Panel", UIElementType::Panel, "", glm::vec2(24, 24), glm::vec2(260, 120));
            if (ImGui::MenuItem("UI Button"))       addUI("UI_Button", UIElementType::Button, "Click Me", glm::vec2(40, 160), glm::vec2(180, 44));
            if (ImGui::MenuItem("UI Progress Bar")) addUI("UI_Bar", UIElementType::ProgressBar, "HP", glm::vec2(30, 80), glm::vec2(240, 28));
            if (ImGui::MenuItem("UI Image"))        addUI("UI_Image", UIElementType::Image, "", glm::vec2(30, 220), glm::vec2(96, 96));
            ImGui::EndMenu();
        }
        ImGui::EndPopup();
    }

    ImGui::BeginChild("##tree",{0,0});
    panelsEnvironment(world,renderer,camera);
    std::vector<int> rootIds;
    childrenByParent.clear();
    filterMatches.clear();
    const auto needle=toLowerUtf8(hierarchySearch);
    for (const auto& obj : world.getObjects()) {
        if (obj.parentId == 0) rootIds.push_back(obj.id);
        else childrenByParent[obj.parentId].push_back(obj.id);
        if (!needle.empty() && toLowerUtf8(obj.name).find(needle)!=std::string::npos) {
            for(const auto* p=&obj;p && filterMatches.insert(p->id).second;p=world.findById(p->parentId)) {}
        }
    }

    for (int id : rootIds) renderHierarchyNode(world, project, lua, camera, id);

    // Root drop area at bottom (unparent dragged object or spawn dropped model)
    ImVec2 avail = ImGui::GetContentRegionAvail();
    if (avail.y < 36.0f) avail.y = 36.0f;
    ImGui::InvisibleButton("##HierRootDrop", ImVec2(-1.0f, avail.y));
    if (ImGui::BeginDragDropTarget()) {
        if (const ImGuiPayload* payload = ImGui::AcceptDragDropPayload("FLUX_HIER_OBJ")) {
            int draggedId = *static_cast<const int*>(payload->Data);
            pushUndo(world);
            world.setParent(draggedId, 0);
        }
        if (const ImGuiPayload* payload = ImGui::AcceptDragDropPayload("FLUX_ASSET_MODEL")) {
            std::string mdlPath(static_cast<const char*>(payload->Data));
            pushUndo(world);
            std::string objName = fs::u8path(mdlPath).stem().u8string();
            auto* o = world.createObject(objName.empty() ? "Model" : objName, ObjectShape::CustomModel,
                camera.Position + camera.Front * 4.5f, glm::vec3(1.0f));
            o->mesh.modelPath = mdlPath;
                    world.rebuildPhysicsBody(*o);
            o->mesh.albedo = glm::vec3(1.0f);
            selectionType = HierarchySelection::SceneObject;
            selectedObjectId = o->id;
        }
        if (const ImGuiPayload* payload = ImGui::AcceptDragDropPayload("FLUX_ASSET_PREFAB")) {
            std::string pPath(static_cast<const char*>(payload->Data));
            pushUndo(world);
            auto* o = project.instantiatePrefab(pPath, world, camera.Position + camera.Front * 4.5f);
            if (o) {
                selectionType = HierarchySelection::SceneObject;
                selectedObjectId = o->id;
            }
        }
        ImGui::EndDragDropTarget();
    }

    ImGui::EndChild();
    ImGui::End();
}

void EditorUI::placePiece(World& world, RenderSystem& renderer, int key, glm::vec3 origin, glm::vec3 dir, bool drop) {
    auto* env=renderer.getEnvironment();
    if(!env) return;
    auto& lib=env->library();
    auto* part=lib.get(key);
    if(!part) return;
    auto hit=lib.trace(origin,dir,drop?90.f:4.7f,true);
    auto dims=part->upper-part->lower;
    glm::vec3 p=origin+dir*3.25f;
    if(hit.hit && hit.normal.y>.65f) p=hit.point;
    else {
        if(hit.hit) p=hit.point+hit.normal*(.04f+.5f*glm::dot(glm::abs(hit.normal),dims));
        auto support=lib.trace(p+glm::vec3(0,.15f,0),{0,-1,0},24,true);
        if(support.hit) p.y=support.point.y;
        else if(!hit.hit){
            if(drop && dir.y<-.01f && origin.y>0) p=origin+dir*std::min(90.f,-origin.y/dir.y);
            p.y=0.f;
        }
    }
    pushUndo(world);
    if(auto* obj=lib.spawn(world,key,p)){
        choose(obj->id);
        gizmoMode=GizmoMode::Move;
    }
}

void EditorUI::renderPalette(World& world,RenderSystem& renderer,Camera& camera) {
    auto* env=renderer.getEnvironment();
    if(!env || !env->library().size())return;
    if(!ImGui::Begin("Models")){ImGui::End();return;}
    glass.floatingPanel();
    auto& lib=env->library();
    static ImGuiTextFilter query;
    float width=ImGui::GetContentRegionAvail().x;
    Studio::filter("##ObjectLibrary",allParts?"Search parts or categories":"Search models",query,
                   std::clamp(width-130*uiScale,84*uiScale,208*uiScale));
    if(width>230*uiScale)ImGui::SameLine(0,12);
    Studio::toggle("All parts",&allParts);
    matchingParts.clear();
    if(allParts){
        placedParts.assign(lib.size()+1,0);
        for(const auto& item:world.getObjects())
            if(item.mesh.shape==ObjectShape::SetPiece && lib.get(item.mesh.part))placedParts[item.mesh.part]=item.id;
        missingParts.clear();
        for(int key=1;key<=int(lib.size());++key){
            auto& part=*lib.get(key);
            if(query.IsActive() && !query.PassFilter(part.label) && !query.PassFilter(part.category))continue;
            matchingParts.push_back(key);
            if(!placedParts[key])missingParts.push_back(key);
        }
        if(!missingParts.empty()){
            if(width>480*uiScale)ImGui::SameLine(0,12);
            const auto title="Add missing ("+std::to_string(missingParts.size())+")";
            if(ImGui::Button(title.c_str())){
                pushUndo(world);
                if(auto* group=lib.addGroup(world,missingParts)){
                    choose(group->id);
                    notice("Added "+std::to_string(missingParts.size())+" parts");
                }
            }
            ImGui::SetItemTooltip("Add missing search results at source positions, grouped by category");
        }
    }else{
        for(int key:lib.palette())if(query.PassFilter(lib.get(key)->label))matchingParts.push_back(key);
    }
    if(width>(allParts && !missingParts.empty()?640:445)*uiScale){
        ImGui::SameLine(0,16);ImGui::AlignTextToFramePadding();
        ImGui::TextDisabled("%d %s",int(matchingParts.size()),allParts?"parts":"models");
    }
    if(width>(allParts && missingParts.empty()?780:1010)*uiScale){
        ImGui::SameLine(0,16);
        ImGui::TextDisabled("Drag into the scene or double-click to add");
    }
    if(!allParts && width>640*uiScale){
        ImGui::SameLine(ImGui::GetCursorStartPos().x+width-180*uiScale);
        ImGui::TextDisabled("Size");ImGui::SameLine();
        ImGui::SetNextItemWidth(-1);
        Studio::number("##tileSize",&modelSize,72.f,196.f,"",ImGuiSliderFlags_AlwaysClamp);
        if(ImGui::IsItemHovered())ImGui::SetTooltip("%.0f px",modelSize);
    }
    ImGui::Spacing();
    ImGui::BeginChild("Model library");
    const float gap=ImGui::GetStyle().ItemSpacing.x;
    const int columns=std::max(1,int((ImGui::GetContentRegionAvail().x+gap)/(modelSize*uiScale+gap)));
    const float size=std::floor((ImGui::GetContentRegionAvail().x+gap)/columns-gap);
    int item=0;
    if(matchingParts.empty()){
        ImGui::TextDisabled("No models match this search");
        if(ImGui::Button("Clear search"))query.Clear();
    }else if(allParts){
        const auto flags=ImGuiTableFlags_RowBg|ImGuiTableFlags_Resizable|ImGuiTableFlags_SizingStretchProp;
        if(ImGui::BeginTable("Parts",5,flags)){
            ImGui::TableSetupColumn("ID",ImGuiTableColumnFlags_WidthFixed,46*uiScale);
            ImGui::TableSetupColumn("Part",ImGuiTableColumnFlags_WidthStretch,1.5f);
            ImGui::TableSetupColumn("Category",ImGuiTableColumnFlags_WidthStretch,1.f);
            ImGui::TableSetupColumn("Size (m)",ImGuiTableColumnFlags_WidthFixed,155*uiScale);
            ImGui::TableSetupColumn("Placement",ImGuiTableColumnFlags_WidthFixed,92*uiScale);
            ImGui::TableHeadersRow();
            ImGuiListClipper clip;
            clip.Begin(int(matchingParts.size()));
            while(clip.Step())for(int i=clip.DisplayStart;i<clip.DisplayEnd;++i){
                const int key=matchingParts[i];
                auto& part=*lib.get(key);
                ImGui::PushID(key);
                ImGui::TableNextRow();
                ImGui::TableSetColumnIndex(0);
                ImGui::TextDisabled("%d",key);
                ImGui::TableSetColumnIndex(1);
                if(ImGui::Selectable(part.label,focusedAsset==key,ImGuiSelectableFlags_AllowDoubleClick)){
                    focusedAsset=key;
                    if(ImGui::IsMouseDoubleClicked(0))placePiece(world,renderer,key,camera.Position,camera.Front,false);
                }
                if(ImGui::BeginDragDropSource()){
                    ImGui::SetDragDropPayload("FLUX_PIECE",&key,sizeof(key));
                    ImGui::TextUnformatted(part.label);
                    ImGui::EndDragDropSource();
                }
                ImGui::TableSetColumnIndex(2);
                ImGui::TextDisabled("%s",part.category);
                ImGui::TableSetColumnIndex(3);
                const auto bounds=part.upper-part.lower;
                ImGui::Text("%.2f × %.2f × %.2f",bounds.x,bounds.y,bounds.z);
                ImGui::TableSetColumnIndex(4);
                const int placed=placedParts[key];
                if(ImGui::SmallButton(placed?"Locate":"At source")){
                    if(placed)choose(placed);
                    else{
                        pushUndo(world);
                        auto base=part.center();base.y=part.lower.y;
                        if(auto* obj=lib.spawn(world,key,base))choose(obj->id);
                    }
                    pendingFocus=true;
                }
                ImGui::SetItemTooltip("%s",placed?"Select and frame the instance":"Add at the original position");
                ImGui::PopID();
            }
            ImGui::EndTable();
        }
    }else for(int key:matchingParts){
        auto& info=*lib.get(key);
        if(item++%columns) ImGui::SameLine();
        ImGui::PushID(key);
        ImGui::BeginGroup();
        auto texture=env->icon(key);
        ImVec2 origin=ImGui::GetCursorScreenPos();
        float imageH=std::floor(size*.875f);
        auto* dl=ImGui::GetWindowDrawList();
        ImVec2 edge{origin.x+size,origin.y+imageH};
        ImGui::InvisibleButton("##preview",{size,imageH},ImGuiButtonFlags_EnableNav);
        bool hover=ImGui::IsItemHovered();
        dl->AddImageRounded((ImTextureID)texture,origin,edge,{0,1},{1,0},IM_COL32_WHITE,8);
        dl->AddRect(origin,edge,focusedAsset==key?Studio::accent:hover?Studio::muted:Studio::stroke,8,0,focusedAsset==key?1.5f:1.f);
        if(ImGui::IsItemClicked())focusedAsset=key;
        if(ImGui::IsItemFocused() && ImGui::IsKeyPressed(ImGuiKey_Enter,false))
            placePiece(world,renderer,key,camera.Position,camera.Front,false);
        if(ImGui::BeginDragDropSource(ImGuiDragDropFlags_SourceAllowNullID)){
            ImGui::SetDragDropPayload("FLUX_PIECE",&key,sizeof(key));
            ImGui::Image((ImTextureID)texture,{112,98},{0,1},{1,0});
            ImGui::TextUnformatted(info.label);
            ImGui::EndDragDropSource();
        }
        std::string label=info.label;
        if(ImGui::CalcTextSize(label.c_str()).x>size){
            while(label.size()>2 && ImGui::CalcTextSize(label.c_str()).x>size-17) label.pop_back();
            label+="...";
        }
        ImGui::TextColored(ImGui::ColorConvertU32ToFloat4(focusedAsset==key?Studio::white:Studio::label),"%s",label.c_str());
        ImGui::EndGroup();
        if(ImGui::IsItemHovered()){
            if(ImGui::IsMouseDoubleClicked(0)) placePiece(world,renderer,key,camera.Position,camera.Front,false);
            ImGui::BeginTooltip();
            ImGui::TextUnformatted(info.label);
            auto d=info.upper-info.lower;
            ImGui::TextDisabled("%.2f x %.2f x %.2f m",d.x,d.y,d.z);
            ImGui::EndTooltip();
        }
        ImGui::PopID();
    }
    ImGui::EndChild();
    ImGui::End();
}

void EditorUI::renderSceneViewport(World& world, RenderSystem& renderer, Camera& camera, float x, float y, float w, float h, bool isPlaying) {
    ImGuiWindowFlags flags=ImGuiWindowFlags_NoCollapse|ImGuiWindowFlags_NoScrollbar|ImGuiWindowFlags_NoScrollWithMouse;
    ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding,ImVec2(0,0));
    if(maxScene){
        ImGui::SetNextWindowPos({x,y});
        ImGui::SetNextWindowSize({w,h});
        flags|=ImGuiWindowFlags_NoTitleBar|ImGuiWindowFlags_NoDocking|ImGuiWindowFlags_NoResize|
               ImGuiWindowFlags_NoMove|ImGuiWindowFlags_NoSavedSettings;
    }
    if(!ImGui::Begin(maxScene?"##MaxScene":"Scene",nullptr,flags)){ImGui::End();ImGui::PopStyleVar();return;}
    viewportTools(renderer,camera,isPlaying);

    ImVec2 avail = ImGui::GetContentRegionAvail();
    const auto* env=renderer.getEnvironment();
    const float aspect=avail.x/std::max(avail.y,1.f);
    const auto& settings=renderer.getSettings();
    const float barrel=(!env || settings.bodyLens)?settings.fisheye:0.f;
    auto warp=[&](glm::vec2 p) {
        if(!env)return 1.f+barrel*glm::dot(p,p);
        float r2=(p.x*p.x*aspect*aspect+p.y*p.y)/(1+aspect*aspect);
        return (1.f+barrel*(.87f*r2+.13f*r2*r2))/(1.f+barrel);
    };
    auto pointerDir=[&](){
        auto mouse=ImGui::GetMousePos();
        glm::vec2 p((mouse.x-viewportImageMin.x)*2.f/avail.x-1,1-(mouse.y-viewportImageMin.y)*2.f/avail.y);
        p*=warp(p)*std::tan(glm::radians(camera.Zoom)*.5f);
        return glm::normalize(camera.Front+camera.Right*(p.x*aspect)+camera.Up*p.y);
    };
    if (avail.x > 16.0f && avail.y > 16.0f) {
        viewportSize = glm::ivec2(static_cast<int>(avail.x), static_cast<int>(avail.y));
        unsigned int tex = renderer.getViewportTexture();
        if (tex != 0) {
            ImGui::Image(static_cast<ImTextureID>(tex), avail, ImVec2(0, 1), ImVec2(1, 0));
            ImVec2 imgMin = ImGui::GetItemRectMin();
            viewportImageMin = glm::vec2(imgMin.x, imgMin.y);
            if (!isPlaying && ImGui::BeginDragDropTarget()) {
                auto dropTarget=[&](){
                    auto hit=pickVisible(world,renderer,camera.Position,pointerDir());
                    return hit.hit?world.findById(hit.objectId):nullptr;
                };
                if(env)if(const auto* surface=ImGui::AcceptDragDropPayload("FLUX_PBR")){
                    if(auto* obj=dropTarget())applySurface(*obj,static_cast<const char*>(surface->Data));
                    else notice("Drop the material on a visible surface");
                }
                if(const auto* payload=ImGui::AcceptDragDropPayload("FLUX_MATERIAL")){
                    if(auto* obj=dropTarget()){
                        history.finish();history.edit(History::Properties(*obj));history.finish();
                        obj->mesh.materialGraph=static_cast<const char*>(payload->Data);
                        choose(obj->id);notice("Assigned shader graph to "+obj->name);
                    }else notice("Drop the graph on a visible surface");
                }
                if(const auto* payload=ImGui::AcceptDragDropPayload("FLUX_ASSET_TEX")){
                    if(auto* obj=dropTarget();obj && obj->mesh.shape!=ObjectShape::SetPiece){
                        history.finish();history.edit(History::Properties(*obj));history.finish();
                        obj->mesh.materialOverride.clear();obj->mesh.materialGraph.clear();
                        obj->mesh.texturePath=static_cast<const char*>(payload->Data);
                        obj->mesh.albedo=glm::vec3(1);choose(obj->id);notice("Assigned texture to "+obj->name);
                    }else notice("Drop a texture on a model or primitive");
                }
                if(const auto* payload=ImGui::AcceptDragDropPayload("FLUX_PIECE"))
                    placePiece(world,renderer,*static_cast<const int*>(payload->Data),camera.Position,pointerDir(),true);
                auto dropPosition=[&](){
                    auto ray=pointerDir();
                    auto hit=pickVisible(world,renderer,camera.Position,ray);
                    if(hit.hit)return hit.point;
                    float distance=ray.y<-.01f && camera.Position.y>0 ?
                        std::min(-camera.Position.y/ray.y,90.f):4.5f;
                    return camera.Position+ray*distance;
                };
                if (const ImGuiPayload* payload = ImGui::AcceptDragDropPayload("FLUX_ASSET_MODEL")) {
                    std::string mdlPath(static_cast<const char*>(payload->Data));
                    pushUndo(world);
                    std::string objName = fs::u8path(mdlPath).stem().u8string();
                    auto* o = world.createObject(objName.empty() ? "Model" : objName, ObjectShape::CustomModel,
                        dropPosition(), glm::vec3(1.0f));
                    o->mesh.modelPath = mdlPath;
                    world.rebuildPhysicsBody(*o);
                    o->mesh.albedo = glm::vec3(1.0f);
                    selectionType = HierarchySelection::SceneObject;
                    selectedObjectId = o->id;
                }
                if (const ImGuiPayload* payload = ImGui::AcceptDragDropPayload("FLUX_ASSET_PREFAB")) {
                    std::string pPath(static_cast<const char*>(payload->Data));
                    pushUndo(world);
                    if (currentProject) {
                        auto* o = currentProject->instantiatePrefab(pPath, world, dropPosition());
                        if (o) {
                            selectionType = HierarchySelection::SceneObject;
                            selectedObjectId = o->id;
                        }
                    }
                }
                ImGui::EndDragDropTarget();
            }
        }
    }
    viewportHovered = ImGui::IsWindowHovered() && !hud.blocks() &&
        !(paletteBounds.z>0 && ImGui::IsMouseHoveringRect({paletteBounds.x,paletteBounds.y},{paletteBounds.z,paletteBounds.w}));

    // 3D Gizmo picking & dragging (only in Edit mode)
    if (!isPlaying && (viewportHovered || env) && avail.x > 16.0f && avail.y > 16.0f) {
        ImVec2 imgMin(viewportImageMin.x,viewportImageMin.y);
        ImVec2 imgMax(imgMin.x+avail.x,imgMin.y+avail.y);
        ImVec2 mouse = ImGui::GetMousePos();

        glm::mat4 proj = glm::perspective(glm::radians(camera.Zoom), avail.x / avail.y, 0.1f, 250.0f);
        glm::mat4 view = camera.GetViewMatrix();
        glm::mat4 vp = proj * view;

        auto projectToScreen = [&](const glm::vec3& wp, ImVec2& out) -> bool {
            glm::vec4 clip = vp * glm::vec4(wp, 1.0f);
            if (clip.w <= 0.001f) return false;
            glm::vec3 ndc = glm::vec3(clip) / clip.w;
            if(barrel>0) {
                glm::vec2 p(ndc);
                float lower=0,upper=1.f+barrel;
                for(int i=0;i<16;++i) {
                    float k=(lower+upper)*.5f;
                    if(k*warp(p*k)>1) upper=k; else lower=k;
                }
                ndc*=(lower+upper)*.5f;
            }
            out.x = imgMin.x + (ndc.x * 0.5f + 0.5f) * avail.x;
            out.y = imgMin.y + (1.0f - (ndc.y * 0.5f + 0.5f)) * avail.y;
            return true;
        };

        SceneObject* selObj = (selectionType == HierarchySelection::SceneObject) ? world.findById(selectedObjectId) : nullptr;
        glm::vec3 objOrigin = selObj ? world.getWorldPosition(selObj->id) : glm::vec3(0.0f);
        float gScale = selObj ? std::max(0.5f, glm::length(objOrigin - camera.Position) * 0.16f) : 1.0f;

        if(env && selObj){
            auto* dl=ImGui::GetWindowDrawList();
            ImVec2 a,b;
            if(projectToScreen(objOrigin,a)) {
                dl->PushClipRect(imgMin,imgMax,true);
                const ImU32 axisColor[]={IM_COL32(251,90,75,255),IM_COL32(107,222,113,255),IM_COL32(80,165,252,255)};
                for(int i=0;i<3;i++){
                    glm::vec3 axis(0);axis[i]=gScale;
                    if(!projectToScreen(objOrigin+axis,b)) continue;
                    ImU32 c=draggingAxis==i?IM_COL32(255,221,90,255):axisColor[i];
                    dl->AddLine(a,b,IM_COL32(0,0,0,164),5);
                    dl->AddLine(a,b,c,2.6f);
                    if(gizmoMode==GizmoMode::Scale) dl->AddRectFilled({b.x-5,b.y-5},{b.x+5,b.y+5},c);
                    else if(gizmoMode==GizmoMode::Rotate) dl->AddCircle(b,7,c,20,3);
                    else dl->AddCircleFilled(b,5,c);
                    const char* names[]={"X","Y","Z"};
                    dl->AddText({b.x+7,b.y-9},c,names[i]);
                }
                dl->AddCircleFilled(a,7,IM_COL32(15,18,22,245));
                dl->AddCircle(a,6.1f,IM_COL32(255,212,90,255),20,2.f);
                dl->PopClipRect();
            }
        }
        auto& fx=renderer.getSettings();
        bool split=fx.compareGrade && !fx.diagnostic && !pickFocus;
        if(!split || !ImGui::IsMouseDown(0))dragSplit=false;
        if(split && viewportHovered && ImGui::IsMouseHoveringRect(imgMin,imgMax) &&
           std::abs(mouse.x-imgMin.x-fx.comparisonSplit*avail.x)<10.f){
            ImGui::SetMouseCursor(ImGuiMouseCursor_ResizeEW);
            if(ImGui::IsMouseClicked(0))dragSplit=true;
        }
        if(dragSplit){
            fx.comparisonSplit=std::clamp((mouse.x-imgMin.x)/avail.x,.08f,.92f);
            if(ImGui::IsMouseDoubleClicked(0))fx.comparisonSplit=.5f;
            ImGui::SetMouseCursor(ImGuiMouseCursor_ResizeEW);
        }
        if (!dragSplit && viewportHovered && ImGui::IsMouseClicked(0) && ImGui::IsMouseHoveringRect(imgMin, imgMax)) {
            draggingAxis = -1;
            if (selObj) {
                ImVec2 sO, sA[3];
                glm::vec3 axes[3] = { {1,0,0}, {0,1,0}, {0,0,1} };
                if (projectToScreen(objOrigin, sO)) {
                    float bestDist = 11.0f;
                    for (int a = 0; a < 3; ++a) {
                        if (projectToScreen(objOrigin + axes[a] * gScale, sA[a])) {
                            float d = distPointToSegment2D(mouse, sO, sA[a]);
                            if (d < bestDist) {
                                bestDist = d;
                                draggingAxis = a;
                            }
                        }
                    }
                    auto ray=pointerDir();
                    float dx=mouse.x-sO.x,dy=mouse.y-sO.y;
                    if(env && gizmoMode==GizmoMode::Move && dx*dx+dy*dy<76 && std::abs(ray.y)>.025f) {
                        draggingAxis=3;
                        grabOrigin=objOrigin;
                        grabOffset=objOrigin-(camera.Position+ray*((objOrigin.y-camera.Position.y)/ray.y));
                    }
                }
                if(draggingAxis!=-1){
                    dragDistance=0;
                    dragStart=gizmoMode==GizmoMode::Move?selObj->position:
                        gizmoMode==GizmoMode::Rotate?selObj->rotation:selObj->scale;
                    dragEdit.emplace(*selObj);
                }
            }

            if (draggingAxis == -1) {
                const auto rayOrig=camera.Position,rayDir=pointerDir();
                auto hit=pickVisible(world,renderer,rayOrig,rayDir,true);
                int hitId=hit.objectId;
                float bestT=hit.distance;
                if(pickFocus){
                    auto& s=renderer.getSettings();
                    if(hitId!=0){
                        history.edit(History::Appearance(world,s),0);
                        s.focusDistance=std::clamp(glm::dot(camera.Front,rayOrig+rayDir*bestT-camera.Position),.15f,150.f);
                        if(s.apertureBlur==0.f)s.apertureBlur=6.f;
                        notice("Focus distance set");
                    }else notice("No surface at this point");
                    pickFocus=false;
                }else choose(hitId);
            }
        }

        if(draggingAxis==3 && selObj && ImGui::IsMouseDown(0)){
            auto ray=pointerDir();
            if(std::abs(ray.y)>.025f) {
                float t=(grabOrigin.y-camera.Position.y)/ray.y;
                if(t>0 && t<120) {
                    glm::vec3 p=camera.Position+ray*t+grabOffset;
                    if(snap!=ImGui::GetIO().KeyCtrl){
                        p.x=std::round(p.x/snapMove)*snapMove;
                        p.z=std::round(p.z/snapMove)*snapMove;
                    }
                    if(selObj->parentId) p=glm::vec3(glm::inverse(world.getWorldMatrix(selObj->parentId))*glm::vec4(p,1));
                    world.setObjectPosition(selObj,p);
                }
            }
        } else if (draggingAxis >= 0 && draggingAxis<3 && selObj && ImGui::IsMouseDown(0)) {
            ImVec2 md = ImGui::GetIO().MouseDelta;
            if (md.x != 0.0f || md.y != 0.0f) {
                glm::vec3 axes[3] = { {1,0,0}, {0,1,0}, {0,0,1} };
                glm::vec3 axis = axes[draggingAxis];
                ImVec2 sO, sTip;
                if (projectToScreen(objOrigin, sO) && projectToScreen(objOrigin + axis * gScale, sTip)) {
                    float dx = sTip.x - sO.x, dy = sTip.y - sO.y;
                    float len2 = dx * dx + dy * dy;
                    if (len2 > 1.0f) {
                        float projPixels = (md.x * dx + md.y * dy) / std::sqrt(len2);
                        float worldDelta = projPixels * gScale / std::max(std::sqrt(len2),12.f);
                        float unit=gizmoMode==GizmoMode::Move?snapMove:gizmoMode==GizmoMode::Rotate?snapRotate:snapScale;
                        dragDistance+=(gizmoMode==GizmoMode::Rotate?projPixels*.76f:worldDelta)*
                                      (ImGui::GetIO().KeyShift?.158f:1.f);
                        float delta=snap!=ImGui::GetIO().KeyCtrl?std::round(dragDistance/unit)*unit:dragDistance;
                        if (gizmoMode == GizmoMode::Move) {
                            if(selObj->parentId) axis=glm::mat3(glm::inverse(world.getWorldMatrix(selObj->parentId)))*axis;
                            world.setObjectPosition(selObj, dragStart + axis * delta);
                        } else if (gizmoMode == GizmoMode::Rotate) {
                            world.setObjectRotation(selObj, dragStart + axis * delta);
                        } else if (gizmoMode == GizmoMode::Scale) {
                            world.setObjectScale(selObj,glm::max(glm::vec3(.05f),dragStart+axis*delta));
                        }
                    }
                }
            }
        } else if (!ImGui::IsMouseDown(0)) {
            draggingAxis = -1;
        }
    } else if (!ImGui::IsMouseDown(0)) {
        draggingAxis = -1;
    }

    if(dragEdit && (!ImGui::IsMouseDown(0) || draggingAxis<0)){
        if(auto* o=world.findById(dragEdit->id);o && dragEdit->changed(*o))history.edit(std::move(*dragEdit));
        dragEdit.reset();
    }
    if(avail.x>32 && avail.y>32)viewportOverlay(world,camera,renderer,isPlaying);
    ImGui::End();
    ImGui::PopStyleVar();
}

void EditorUI::renderInspector(World& world, RenderSystem& renderer, LuaEngine& lua, ProjectManager& project,
                               Camera& camera) {
    ImGui::SetNextWindowSizeConstraints({260,230},{FLT_MAX,FLT_MAX});
    if(!ImGui::Begin("Inspector",nullptr,ImGuiWindowFlags_NoCollapse|ImGuiWindowFlags_NoScrollbar|ImGuiWindowFlags_NoScrollWithMouse)){
        deck.listening=-1;ImGui::End();return;
    }
    glass.floatingPanel();
    inspectorTabs();
    ImGui::PushID(deck.tab);
    ImGui::BeginChild("##InspectorBody");
    ImGui::PushStyleVar(ImGuiStyleVar_Alpha,ImGui::GetStyle().Alpha*(.65f+.35f*tabMix));
    if(deck.tab==Studio::ControlDeck::Scene){
        Studio::focusProperty(jumpGroup,jumpField,jumpFlash);
        sceneProperties(world,renderer,lua,project);
        jumpFlash=std::max(0.f,jumpFlash-ImGui::GetIO().DeltaTime);
        if(jumpFlash==0){jumpGroup.clear();jumpField.clear();}
    }else{
        deck.draw(world,renderer,world.findById(getSelectedObjectId()),hud,glass.enabled,uiScale,snap,snapMove,snapRotate,snapScale,camera);
    }
    ImGui::PopStyleVar();
    ImGui::EndChild();
    ImGui::PopID();
    ImGui::End();
}

static bool modelFile(const std::string& path){
    auto ext=toLowerUtf8(fs::u8path(path).extension().u8string());
    return ext==".obj"||ext==".fbx"||ext==".glb"||ext==".gltf"||ext==".dae"||ext==".3ds";
}

void EditorUI::sceneProperties(World& world,RenderSystem& renderer,LuaEngine& lua,ProjectManager& project){
    if(jumpFlash>0 && jumpGroup=="Object" && jumpFlash>=.99f)ImGui::SetScrollY(0);
    RenderSettings& s = renderer.getSettings();

    if (!s.environmentFile.empty() && selectionType != HierarchySelection::SceneObject) {
        renderEnvironmentInspector(world,renderer);
    } else if (selectionType == HierarchySelection::StarLight) {
        ImGui::Text("Star Light");
        ImGui::Separator();
        glm::vec3 lp = world.getLightPos();
        glm::vec3 lc = world.getLightColor();
        float li = world.getLightIntensity();
        Studio::seek("Position");
        if (ImGui::DragFloat3("Position", &lp[0], 0.25f)) world.setLightPos(lp);
        Studio::seek("Color");
        if (ImGui::ColorEdit3("Color", &lc[0])) world.setLightColor(lc);
        if (Studio::number("Intensity", &li, 0.2f, 25.0f)) world.setLightIntensity(li);
        Studio::number("Core Brightness", &s.starBrightness, 0.5f, 5.0f);
        Studio::toggle("Cast Shadows", &s.shadowsEnabled);
        Studio::number("Shadow Ortho Size", &s.shadowOrthoSize, 8.0f, 50.0f);
    } else if (selectionType == HierarchySelection::FogZone) {
        ImGui::Text("Volumetric Fog Zone");
        ImGui::Separator();
        Studio::toggle("Enable Volumetric", &s.volumetricEnabled);
        Studio::toggle("Enable Fog Zone", &s.fogZoneEnabled);
        Studio::seek("Zone Center");
        ImGui::DragFloat3("Zone Center", &s.fogZoneCenter[0], 0.25f);
        Studio::number("Zone Radius", &s.fogZoneRadius, 2.0f, 40.0f);
        Studio::number("Zone Density", &s.fogZoneDensity, 0.0f, 0.3f, "%.3f");
        ImGui::Separator();
        Studio::whole("Ray Steps", &s.volumetricSteps, 12, 96);
        Studio::number("Anisotropy (g)", &s.scatteringG, -0.85f, 0.90f);
        Studio::number("Base Space Dust", &s.fogDensity, 0.0f, 0.05f, "%.4f");
        Studio::number("Beam Intensity", &s.volumetricIntensity, 0.0f, 5.0f);
        Studio::number("Max Ray Distance", &s.maxRayDistance, 20.0f, 150.0f);
    } else if (selectionType == HierarchySelection::Atmosphere) {
        ImGui::PushFont(strong,20);ImGui::TextUnformatted("Sky & camera");ImGui::PopFont();
        ImGui::Separator();
        const char* skyModes[] = { "Procedural space", "Custom cubemap", "Studio" };
        Studio::seek("Sky Mode");
        ImGui::Combo("Sky Mode", &s.skyMode, skyModes, IM_ARRAYSIZE(skyModes));
        if (s.skyMode == 1) {
            char skyBuf[256] = {};
            std::strncpy(skyBuf, s.skyboxFolder.c_str(), sizeof(skyBuf) - 1);
            Studio::seek("Cubemap Folder");
            if (ImGui::InputText("Cubemap Folder", skyBuf, sizeof(skyBuf))) s.skyboxFolder = skyBuf;
            if (ImGui::Button("Load Skybox")) {
                if (renderer.loadCustomSkybox(s.skyboxFolder)) lua.appendLog("[Skybox] Loaded cubemap: " + s.skyboxFolder);
                else lua.appendLog("[Skybox] Failed to load 6 faces from " + s.skyboxFolder);
            }
        } else if(s.skyMode==0){
            Studio::seek("Space background");
            ImGui::ColorEdit3("Space background", &s.spaceBgColor[0]);
            Studio::number("Star Density", &s.starDensity, 0.0f, 2.5f);
            Studio::number("Dust Nebula", &s.nebulaIntensity, 0.0f, 2.0f);
        }
        ImGui::Separator();
        gradeControls(world,renderer);
        Studio::number("Vignette", &s.vignetteStrength, 0.0f, 0.7f);
        Studio::number("Fisheye Lens", &s.fisheye, 0.0f, 0.6f);
        Studio::number("Chromatic Aberr.", &s.chromaticAberration, 0.0f, 0.04f);
        Studio::number("Film Grain", &s.filmGrain, 0.0f, 1.0f);
        Studio::toggle("FXAA Anti-Aliasing", &s.fxaaEnabled);
        ImGui::Separator();
        ImGui::Text("Physics Gravity");
        if (ImGui::Button("Zero-G (0,0,0)")) world.setGravity(glm::vec3(0.0f));
        ImGui::SameLine();
        if (ImGui::Button("Earth (-9.81)")) world.setGravity(glm::vec3(0.0f, -9.81f, 0.0f));
    } else {
        SceneObject* obj = world.findById(selectedObjectId);
        if (!obj) {
            ImGui::TextDisabled("Select an object in Hierarchy or Scene.");
        } else {
            Studio::seek("Active");
            bool active=obj->active;
            if (Studio::toggle("##Active", &active)) {
                 world.setObjectActive(obj,active);
            }
            ImGui::SameLine();
            char nameBuf[128] = {};
            std::strncpy(nameBuf, obj->name.c_str(), sizeof(nameBuf) - 1);
            ImGui::SetNextItemWidth(-1);
            Studio::seek("Name");
            if (ImGui::InputText("##ObjName", nameBuf, sizeof(nameBuf))) obj->name = nameBuf;
            ImGui::TextDisabled("Object %d", obj->id);

            const SceneObject* parentObj = world.findById(obj->parentId);
            Studio::field("Parent");
            if (ImGui::BeginCombo("##parent", parentObj ? parentObj->name.c_str() : "(Root)")) {
                if (ImGui::Selectable("(Root)", obj->parentId == 0)) {pushUndo(world);world.setParent(obj->id, 0);}
                for (const auto& cand : world.getObjects()) {
                    if (cand.id == obj->id || world.isDescendant(cand.id, obj->id)) continue;
                    ImGui::PushID(cand.id);
                    if (ImGui::Selectable(cand.name.c_str(), obj->parentId == cand.id)) {pushUndo(world);world.setParent(obj->id, cand.id);}
                    ImGui::PopID();
                }
                ImGui::EndCombo();
            }
            ImGui::PopID();

            ImGui::Separator();

            renderTransform(world,*obj);

            if (obj->mesh.shape==ObjectShape::SetPiece && renderer.getEnvironment()) {
                const auto& lib=renderer.getEnvironment()->library();
                if(auto* piece=lib.get(obj->mesh.part);piece && Studio::group("PBR mesh")){
                    ImGui::TextWrapped("%s  /  %s  ·  #%d",piece->category,piece->label,obj->mesh.part);
                    auto extent=(piece->upper-piece->lower)*obj->scale;
                    ImGui::TextDisabled("%.2f x %.2f x %.2f m",extent.x,extent.y,extent.z);
                    bool rebuild=Studio::flag("Visible",obj->mesh.enabled);
                    Studio::flag("Cast shadows",obj->mesh.castsShadow);
                    if(!obj->collider.enabled && !obj->character.enabled && !obj->softbody.enabled && lib.solid(obj->mesh.part))
                        rebuild|=Studio::flag("Mesh collision",obj->mesh.libraryCollision);
                    if(rebuild)world.rebuildPhysicsBody(*obj);
                    graphField(*obj,project,renderer);
                    Studio::color("Tint",obj->mesh.albedo);
                    Studio::field("UV tiling");
                    ImGui::DragFloat2("##UV",&obj->mesh.uvTiling.x,.01f,.025f,40.f,"%.2f",ImGuiSliderFlags_AlwaysClamp);
                    ImGui::PopID();
                    if(obj->mesh.materialGraph.empty())surfacePicker(*obj,renderer);
                    ImGui::Spacing();
                    if(ImGui::Button("Reset surface")){
                        obj->mesh.materialOverride.clear();obj->mesh.materialGraph.clear();
                        obj->mesh.albedo=glm::vec3(1);obj->mesh.uvTiling=glm::vec2(1);
                    }
                    ImGui::SameLine();
                    if(ImGui::Button("Restore pose")){
                        world.setObjectScale(obj,glm::vec3(1));
                        world.setObjectRotation(obj,glm::vec3(0));
                        world.setObjectPosition(obj,piece->center());
                    }
                    if(ImGui::Button("Export OBJ")){
                        std::ostringstream data;
                        auto name="Part_"+std::to_string(obj->mesh.part)+".obj";
                        auto path=project.getModelsDir()+"/"+name;
                        if(fs::exists(fs::u8path(path)))notice("Already in Models: "+name);
                        else if(lib.writeObj(obj->mesh.part,data) && project.saveText(path,data.str(),false))
                            notice("Saved Models/"+name);
                        else notice("Could not export "+name);
                    }
                    ImGui::SetItemTooltip("Save the mesh with local coordinates, normals and UVs to Assets/Models");
                    ImGui::SameLine();
                    if(ImGui::Button("Replace mesh"))ImGui::OpenPopup("Choose model");
                    if(ImGui::BeginPopup("Choose model")){
                        ImGui::TextDisabled("Project models");
                        for(const auto& file:project.listAssets("Models")){
                            if(!modelFile(file) || !ImGui::Selectable(file.c_str()))continue;
                            auto path=project.getModelsDir()+"/"+file;
                            if(!renderer.getOrLoadModel(path)){notice("Cannot open "+file);break;}
                            obj->mesh.shape=ObjectShape::CustomModel;
                            obj->mesh.modelPath=path;
                            obj->mesh.part=0;
                            if(!obj->collider.enabled && obj->mesh.libraryCollision){
                                obj->collider.enabled=true;
                                obj->collider.shape=ColliderShape::Mesh;
                            }
                            world.rebuildPhysicsBody(*obj);
                            break;
                        }
                        ImGui::EndPopup();
                    }
                }
            }else if(obj->mesh.enabled && Studio::group("Mesh renderer")){
                auto& mesh=obj->mesh;
                const char* shapes[]={"None","Box","Sphere","Plane","Cylinder","Model"};
                int shape=static_cast<int>(mesh.shape);
                Studio::field("Shape");
                if(ImGui::Combo("##shape",&shape,shapes,IM_ARRAYSIZE(shapes))){
                    mesh.shape=static_cast<ObjectShape>(shape);mesh.enabled=shape!=0;
                    world.rebuildPhysicsBody(*obj);
                }
                ImGui::PopID();
                if(mesh.shape==ObjectShape::CustomModel){
                    Studio::field("Model");
                    const auto previous=mesh.modelPath;
                    auto shortName=fs::u8path(mesh.modelPath).filename().u8string();
                    if(ImGui::BeginCombo("##path",shortName.empty()?"Choose model":shortName.c_str())){
                        if(ImGui::Selectable("Browse...")){
                            auto path=browseFileDialog(L"3D models\0*.obj;*.fbx;*.gltf;*.glb;*.dae;*.3ds\0All Files\0*.*\0",L"Select model");
                            std::string error;
                            if(!path.empty() && !project.importAsset(path,ProjectManager::AssetKind::Model,mesh.modelPath,error))notice(error);
                        }
                        if(ImGui::Selectable("None",mesh.modelPath.empty()))mesh.modelPath.clear();
                        for(auto& asset:project.listAssets("Models"))
                            if(modelFile(asset) && ImGui::Selectable(asset.c_str(),shortName==asset))mesh.modelPath=project.getModelsDir()+"/"+asset;
                        ImGui::EndCombo();
                    }
                    if(ImGui::BeginDragDropTarget()){
                        if(auto* p=ImGui::AcceptDragDropPayload("FLUX_ASSET_MODEL"))mesh.modelPath=static_cast<const char*>(p->Data);
                        ImGui::EndDragDropTarget();
                    }
                    if(previous!=mesh.modelPath)world.rebuildPhysicsBody(*obj);
                    ImGui::PopID();
                }
                Studio::flag("Cast shadows",mesh.castsShadow);
                graphField(*obj,project,renderer);
                if(mesh.materialGraph.empty()){
                    if(renderer.getEnvironment())surfacePicker(*obj,renderer);
                    if(mesh.materialOverride.empty()){
                    Studio::field("Preset");
                    if(ImGui::BeginCombo("##preset","Choose material")){
                        struct Surface {const char* name;glm::vec3 color;float rough,metal,glow;};
                        const Surface presets[]={
                            {"Unpainted stone",{.35f,.34f,.32f},.88f,.05f,0},
                            {"Steel",{.55f,.58f,.62f},.28f,.9f,0},
                            {"Obsidian",{.06f,.06f,.08f},.14f,.25f,0},
                            {"Gold",{.85f,.68f,.30f},.22f,.95f,0},
                            {"Porcelain",{.86f,.86f,.83f},.23f,.01f,0},
                            {"Beacon",{.85f,.90f,1.f},.3f,.04f,2}
                        };
                        for(auto& v:presets){
                            ImGui::ColorButton(v.name,{v.color.r,v.color.g,v.color.b,1},ImGuiColorEditFlags_NoTooltip,{16,16});
                            ImGui::SameLine();
                            if(ImGui::Selectable(v.name)){
                                mesh.albedo=v.color;mesh.roughness=v.rough;mesh.metallic=v.metal;
                                mesh.emissionColor=v.glow?v.color:glm::vec3(0);mesh.emissionStrength=v.glow;
                            }
                        }
                        ImGui::EndCombo();
                    }
                    ImGui::PopID();
                    }
                    const bool mapped=!mesh.materialOverride.empty();
                    Studio::color(mapped?"Tint":"Base color",mesh.albedo);
                    Studio::slider(mapped?"Rough scale":"Roughness",mesh.roughness,.04f,1.f);
                    Studio::slider(mapped?"Metal scale":"Metallic",mesh.metallic,0,1);
                    Studio::color("Emission",mesh.emissionColor);
                    Studio::slider("Strength",mesh.emissionStrength,0,32);
                }
                if(jumpFlash>=.99f && jumpGroup=="Mesh renderer")ImGui::SetNextItemOpen(true);
                if(ImGui::TreeNodeEx("Texture maps",ImGuiTreeNodeFlags_DefaultOpen|ImGuiTreeNodeFlags_SpanAvailWidth)){
                    if(mesh.materialOverride.empty()){
                    renderTexturePicker("Base map",mesh.texturePath,project);
                    renderTexturePicker("Normal map",mesh.normalMapPath,project);
                    if(mesh.materialGraph.empty())renderTexturePicker("Roughness",mesh.roughnessMapPath,project);
                    }
                    Studio::field("UV tiling");
                    ImGui::DragFloat2("##UV",&mesh.uvTiling.x,.025f,.01f,512.f,"%.2f",ImGuiSliderFlags_AlwaysClamp);
                    ImGui::PopID();
                    ImGui::TreePop();
                }
                if(ImGui::Button("Remove renderer"))mesh.enabled=false;
            }

            // Collider Component
            if(obj->collider.enabled && !obj->character.enabled && !obj->softbody.enabled && Studio::group("Collider")){
                auto& c=obj->collider;
                const char* names[]={"None","Box","Sphere","Capsule","Cylinder","Plane","Mesh"};
                int kind=int(c.shape);
                Studio::field("Shape");
                bool edit=ImGui::Combo("##collider",&kind,names,IM_ARRAYSIZE(names));
                ImGui::PopID();
                if(edit)c.shape=ColliderShape(kind);
                if(c.shape==ColliderShape::Box || c.shape==ColliderShape::Plane || c.shape==ColliderShape::Mesh){
                    Studio::field("Size");
                    edit|=ImGui::DragFloat3("##size",&c.size.x,.02f,.001f,10000.f,"%.2f",ImGuiSliderFlags_AlwaysClamp);
                    ImGui::PopID();
                }
                if(c.shape==ColliderShape::Mesh){
                    edit|=Studio::flag("Convex hull",c.isConvex);
                    ImGui::TextDisabled("%s",c.isConvex || (obj->rigidbody.enabled && !obj->rigidbody.isKinematic && obj->rigidbody.mass>0)
                        ?"Convex hull for moving bodies":"Triangle mesh for static geometry");
                }else if(c.shape==ColliderShape::Sphere || c.shape==ColliderShape::Capsule || c.shape==ColliderShape::Cylinder){
                    edit|=Studio::slider("Radius",c.radius,.005f,100.f,"%.3f m",true);
                    if(c.shape!=ColliderShape::Sphere)
                        edit|=Studio::slider(c.shape==ColliderShape::Capsule?"Tube height":"Height",c.height,.01f,100.f,"%.2f m",true);
                }
                Studio::field("Center");
                edit|=ImGui::DragFloat3("##center",&c.center.x,.02f,-10000.f,10000.f,"%.2f");
                ImGui::PopID();
                edit|=Studio::flag("Trigger",c.isTrigger);
                if(ImGui::Button("Remove collider")){c.enabled=false;edit=true;}
                if(edit)world.rebuildPhysicsBody(*obj);
            }
            if(obj->rigidbody.enabled && Studio::group("Rigidbody")){
                auto& rb=obj->rigidbody;
                bool edit=Studio::flag("Kinematic",rb.isKinematic);
                if(!rb.isKinematic){
                    edit|=Studio::slider("Mass",rb.mass,.005f,10000.f,"%.2f kg",true);
                    edit|=Studio::slider("Gravity scale",rb.gravityScale,-3.f,5.f,"%.2f x");
                    edit|=Studio::flag("Continuous",rb.continuous);
                }
                edit|=Studio::slider("Friction",rb.friction,0.f,2.f);
                edit|=Studio::slider("Bounce",rb.restitution,0,1);
                edit|=Studio::slider("Linear drag",rb.linearDamping,0,1);
                edit|=Studio::slider("Angular drag",rb.angularDamping,0,1);
                Studio::field("Lock rotation");
                edit|=Studio::toggle("X",&rb.freezeRotationX);ImGui::SameLine();
                edit|=Studio::toggle("Y",&rb.freezeRotationY);ImGui::SameLine();
                edit|=Studio::toggle("Z",&rb.freezeRotationZ);ImGui::PopID();
                if(!obj->collider.enabled || obj->collider.shape==ColliderShape::None){
                    if(ImGui::Button("Add box collider")){obj->collider.enabled=true;obj->collider.shape=ColliderShape::Box;edit=true;}
                }
                if(!rb.isKinematic && rb.mass>0){
                    if(ImGui::Button("Impulse up"))world.applyImpulse(obj,{0,3.f*rb.mass,0});
                    ImGui::SetItemTooltip("Add 3 m/s upward velocity");
                    ImGui::SameLine();
                }
                if(ImGui::Button("Remove rigidbody")){rb.enabled=false;rb.isKinematic=false;edit=true;}
                if(edit)world.rebuildPhysicsBody(*obj);
            }

            // Audio Source Component
            if (obj->audio.enabled && Studio::group("Audio source")) {
                char aBuf[260];
                strncpy(aBuf, obj->audio.clipPath.c_str(), sizeof(aBuf));
                aBuf[sizeof(aBuf) - 1] = '\0';
                Studio::seek("Sound Clip");
                if (ImGui::InputText("Sound Clip", aBuf, sizeof(aBuf))) obj->audio.clipPath = aBuf;
                ImGui::SameLine();
                if (ImGui::Button("...##audClip")) {
                    std::string picked = browseFileDialog(L"Audio Files (*.wav;*.mp3;*.ogg;*.flac)\0*.wav;*.mp3;*.ogg;*.flac\0All Files (*.*)\0*.*\0", L"Select Audio Clip");
                    std::string error;
                    if(!picked.empty() && !project.importAsset(picked,ProjectManager::AssetKind::Audio,obj->audio.clipPath,error))
                        notice(error);
                }

                ImGui::Text("Presets:");
                ImGui::SameLine(); if (ImGui::SmallButton("Hit")) obj->audio.clipPath = "sounds/hit.wav";
                ImGui::SameLine(); if (ImGui::SmallButton("Click")) obj->audio.clipPath = "sounds/click.wav";
                ImGui::SameLine(); if (ImGui::SmallButton("Jump")) obj->audio.clipPath = "sounds/jump.wav";
                ImGui::SameLine(); if (ImGui::SmallButton("Pickup")) obj->audio.clipPath = "sounds/pickup.wav";
                ImGui::SameLine(); if (ImGui::SmallButton("Blast")) obj->audio.clipPath = "sounds/explosion.wav";
                ImGui::SameLine(); if (ImGui::SmallButton("Step")) obj->audio.clipPath = "sounds/step.wav";

                Studio::number("Volume", &obj->audio.volume, 0.0f, 1.0f);
                Studio::number("Pitch", &obj->audio.pitch, 0.2f, 3.0f);
                Studio::toggle("Loop", &obj->audio.loop);
                ImGui::SameLine();
                Studio::toggle("3D Audio", &obj->audio.is3D);

                if (ImGui::Button("Preview Sound")) {
                    if (audioEngine && !obj->audio.clipPath.empty()) {
                        audioEngine->playSound2D(obj->audio.clipPath, obj->audio.volume, obj->audio.pitch, false);
                    }
                }
                ImGui::SameLine();
                if (ImGui::Button("Remove AudioSource")) obj->audio.enabled = false;
            }

            // Particle System Component
            if (obj->particles.enabled && Studio::group("Particle system")) {
                renderTexturePicker("Particle Texture", obj->particles.texturePath, project);

                Studio::number("Emission Rate", &obj->particles.emissionRate, 1.0f, 100.0f);
                Studio::number("Lifetime", &obj->particles.lifetime, 0.2f, 5.0f);
                Studio::seek("Start Color");
                ImGui::ColorEdit3("Start Color", &obj->particles.startColor[0]);
                Studio::seek("End Color");
                ImGui::ColorEdit3("End Color", &obj->particles.endColor[0]);
                Studio::number("Start Size", &obj->particles.startSize, 0.05f, 2.0f);
                Studio::number("End Size", &obj->particles.endSize, 0.01f, 1.0f);
                Studio::number("Gravity", &obj->particles.gravity, -10.0f, 10.0f);
                ImGui::Text("Active particles: %d", (int)obj->particles.particles.size());
                if (ImGui::Button("Remove ParticleSystem")) obj->particles.enabled = false;
            }

            if (obj->light.enabled && Studio::group("Light")) {
                const char* lTypes[] = { "Point", "Directional", "Spot" };
                int lt = static_cast<int>(obj->light.type);
                Studio::seek("Type");
                if (ImGui::Combo("Type", &lt, lTypes, IM_ARRAYSIZE(lTypes))) obj->light.type = static_cast<LightType>(lt);
                Studio::seek("Light Color");
                ImGui::ColorEdit3("Light Color", &obj->light.color[0]);
                Studio::number("Intensity", &obj->light.intensity, 0.1f, 30.0f);
                if (obj->light.type != LightType::Directional) {
                    Studio::number("Range", &obj->light.range, 1.0f, 100.0f);
                }
                if (obj->light.type == LightType::Spot) {
                    Studio::number("Spot Cutoff (deg)", &obj->light.spotCutoffDeg, 5.0f, 75.0f);
                }
                if (ImGui::Button("Remove Light")) obj->light.enabled = false;
            }

            if (obj->script.enabled && Studio::group("Lua script")) {
                std::vector<std::string> scripts = project.listAssets("Scripts");
                Studio::seek("Script File");
                if (ImGui::BeginCombo("Script File", obj->script.scriptPath.empty() ? "(None)" : obj->script.scriptPath.c_str())) {
                    for (const auto& sc : scripts) {
                        if (ImGui::Selectable(sc.c_str(), obj->script.scriptPath == sc)) {
                            obj->script.scriptPath = sc;
                            obj->script.started = false;
                        }
                    }
                    ImGui::EndCombo();
                }
                if(!obj->script.scriptPath.empty()){
                    if(ImGui::Button("Edit script"))openScriptInEditor(obj->script.scriptPath,project,lua);
                    ImGui::SameLine();
                }
                if(ImGui::Button("New script")){openNewScriptModal=true;attachScriptId=obj->id;}
                ImGui::SameLine();
                if(ImGui::Button("Remove##script"))obj->script.enabled=false;
            }

            if (obj->camera.enabled && Studio::group("Camera")) {
                Studio::toggle("Is Main Camera (Play Mode)", &obj->camera.isMainCamera);
                const char* projModes[] = { "Perspective", "Orthographic" };
                int pm = obj->camera.orthographic ? 1 : 0;
                Studio::seek("Projection");
                if (ImGui::Combo("Projection", &pm, projModes, IM_ARRAYSIZE(projModes))) {
                    obj->camera.orthographic = (pm == 1);
                }
                if (obj->camera.orthographic) {
                    Studio::number("Ortho Size", &obj->camera.orthoSize, 1.0f, 50.0f);
                } else {
                    Studio::number("FOV", &obj->camera.fov, 20.0f, 120.0f);
                }
                Studio::number("Near Plane", &obj->camera.nearPlane, 0.01f, 2.0f);
                Studio::number("Far Plane", &obj->camera.farPlane, 20.0f, 1000.0f);
                Studio::number("Roll Tilt (deg)", &obj->camera.roll, -45.0f, 45.0f);

                ImGui::Separator();
                ImGui::TextDisabled("Controls & Motion");
                Studio::number("Mouse Sensitivity", &obj->camera.mouseSensitivity, 0.02f, 0.6f, "%.3f");
                Studio::number("Smooth Follow", &obj->camera.smoothFollow, 0.0f, 25.0f);
                Studio::number("Shake Intensity", &obj->camera.shakeIntensity, 0.0f, 2.0f);
                Studio::number("Shake Decay", &obj->camera.shakeDecay, 0.5f, 10.0f);
                if (ImGui::SmallButton("Test Shake")) obj->camera.shakeIntensity = 0.65f;
                ImGui::SameLine();
                Studio::toggle("Preview Effects in Editor", &obj->camera.previewInEditor);

                ImGui::Separator();
                ImGui::Text("Camera Effects (%d)", static_cast<int>(obj->camera.effects.size()));
                ImGui::SameLine();
                if (ImGui::SmallButton("+ Add Effect")) ImGui::OpenPopup("AddCamEffectPopup");

                auto effectLabel = [](CameraEffectType t) -> const char* {
                    switch (t) {
                        case CameraEffectType::Vignette:            return "Vignette";
                        case CameraEffectType::ChromaticAberration: return "Chromatic Aberration";
                        case CameraEffectType::FilmGrain:           return "Film Grain";
                        case CameraEffectType::LensDistortion:      return "Lens Distortion (Fisheye)";
                        case CameraEffectType::Bloom:               return "Bloom / Glow";
                        case CameraEffectType::ColorGrading:        return "Color Grading";
                        case CameraEffectType::PixelateCRT:         return "Pixelate & CRT";
                        case CameraEffectType::Letterbox:           return "Cinematic Letterbox";
                        case CameraEffectType::NightVision:         return "Night Vision (NVG)";
                        case CameraEffectType::Sharpen:             return "Sharpen";
                        case CameraEffectType::RadialBlur:          return "Radial Blur";
                    }
                    return "Effect";
                };

                if (ImGui::BeginPopup("AddCamEffectPopup")) {
                    auto addFxItem = [&](CameraEffectType t, float defInt, float p1 = 1.0f, float p2 = 1.0f) {
                        if (ImGui::MenuItem(effectLabel(t))) {
                            pushUndo(world);
                            CameraEffect fx;
                            fx.type = t;
                            fx.enabled = true;
                            fx.intensity = defInt;
                            fx.param1 = p1;
                            fx.param2 = p2;
                            obj->camera.effects.push_back(fx);
                        }
                    };
                    addFxItem(CameraEffectType::Bloom, 0.65f, 1.1f);
                    addFxItem(CameraEffectType::Vignette, 0.40f);
                    addFxItem(CameraEffectType::ChromaticAberration, 0.008f);
                    addFxItem(CameraEffectType::FilmGrain, 0.35f);
                    addFxItem(CameraEffectType::LensDistortion, 0.22f);
                    addFxItem(CameraEffectType::ColorGrading, 1.15f, 1.10f, 1.0f);
                    addFxItem(CameraEffectType::PixelateCRT, 4.0f, 0.35f);
                    addFxItem(CameraEffectType::Letterbox, 0.11f);
                    addFxItem(CameraEffectType::NightVision, 0.85f);
                    addFxItem(CameraEffectType::Sharpen, 0.45f);
                    addFxItem(CameraEffectType::RadialBlur, 0.50f);
                    ImGui::EndPopup();
                }

                int removeIdx = -1;
                for (int ei = 0; ei < static_cast<int>(obj->camera.effects.size()); ++ei) {
                    auto& fx = obj->camera.effects[ei];
                    ImGui::PushID(ei);
                    ImGui::Separator();
                    Studio::toggle("##fxEn", &fx.enabled);
                    ImGui::SameLine();
                    ImGui::Text("%s", effectLabel(fx.type));
                    ImGui::SameLine(std::max(140.0f, ImGui::GetContentRegionAvail().x - 24.0f));
                    if (ImGui::SmallButton("X")) removeIdx = ei;

                    switch (fx.type) {
                        case CameraEffectType::Vignette:
                            Studio::number("Strength", &fx.intensity, 0.0f, 1.0f); break;
                        case CameraEffectType::ChromaticAberration:
                            Studio::number("Intensity", &fx.intensity, 0.0f, 0.05f, "%.4f"); break;
                        case CameraEffectType::FilmGrain:
                            Studio::number("Noise Amount", &fx.intensity, 0.0f, 2.0f); break;
                        case CameraEffectType::LensDistortion:
                            Studio::number("Distortion", &fx.intensity, -0.5f, 0.8f); break;
                        case CameraEffectType::Bloom:
                            Studio::number("Bloom Intensity", &fx.intensity, 0.0f, 2.5f);
                            Studio::number("Threshold", &fx.param1, 0.2f, 3.0f); break;
                        case CameraEffectType::ColorGrading:
                            Studio::number("Contrast", &fx.intensity, 0.5f, 2.0f);
                            Studio::number("Saturation", &fx.param1, 0.0f, 2.0f);
                            Studio::number("Exposure Mult", &fx.param2, 0.3f, 2.5f);
                            Studio::seek("Tint Color");
                            ImGui::ColorEdit3("Tint Color", &fx.color[0]); break;
                        case CameraEffectType::PixelateCRT:
                            Studio::number("Pixel Size", &fx.intensity, 1.0f, 16.0f, "%.0f");
                            Studio::number("Scanlines", &fx.param1, 0.0f, 1.0f); break;
                        case CameraEffectType::Letterbox:
                            Studio::number("Bar Size", &fx.intensity, 0.0f, 0.35f); break;
                        case CameraEffectType::NightVision:
                            Studio::number("NVG Blend", &fx.intensity, 0.0f, 1.0f); break;
                        case CameraEffectType::Sharpen:
                            Studio::number("Sharpness", &fx.intensity, 0.0f, 2.0f); break;
                        case CameraEffectType::RadialBlur:
                            Studio::number("Blur Strength", &fx.intensity, 0.0f, 2.0f); break;
                    }
                    ImGui::PopID();
                }
                if (removeIdx >= 0) {
                    obj->camera.effects.erase(obj->camera.effects.begin() + removeIdx);
                }

                ImGui::Separator();
                if (ImGui::Button("Remove Camera")) obj->camera.enabled = false;
            }

            if(obj->character.enabled && Studio::group("Character controller")){
                auto& c=obj->character;
                Studio::slider("Speed",c.moveSpeed,0.f,25.f,"%.2f m/s");
                Studio::slider("Jump speed",c.jumpForce,0,20,"%.2f m/s");
                Studio::slider("Gravity",c.gravity,0,50,"%.2f m/s²");
                bool edit=Studio::slider("Radius",c.radius,.05f,2.f,"%.2f m");
                edit|=Studio::slider("Height",c.height,2.f*c.radius+.005f,7.f,"%.2f m");
                if(edit)world.enableCharacterController(*obj);
                Studio::slider("Max slope",c.slopeLimit,0.f,85.f,"%.1f deg");
                Studio::slider("Step height",c.stepHeight,0.f,.85f,"%.2f m");
                Studio::slider("Edge grace",c.groundGrace,0,.4f,"%.3f s");
                Studio::slider("Jump buffer",c.jumpBuffer,0,.4f,"%.3f s");
                Studio::flag("Grab objects",c.canGrab);
                if(c.canGrab){
                    Studio::slider("Range",c.grabRange,.5f,15.f,"%.1f m");
                    Studio::slider("Distance",c.grabDistance,.4f,std::max(.5f,c.grabRange),"%.1f m");
                    Studio::slider("Throw force",c.throwForce,2.f,50.f);
                    if(c.grabbedObjectId)ImGui::TextDisabled("Holding object %d",c.grabbedObjectId);
                }
                if(ImGui::Button("Remove controller")){
                    world.disableCharacterController(*obj);
                    world.rebuildPhysicsBody(*obj);
                }
            }

            if (obj->softbody.enabled && Studio::group("SoftBody (Jelly / Cloth / Rope)")) {
                bool sbRebuild = false;
                bool sbLiveUpdate = false;
                const char* sbShapes[] = { "Jelly Cube", "Jelly Sphere", "Cloth Sheet", "Rope" };
                int sbs = static_cast<int>(obj->softbody.shape);
                Studio::seek("SoftBody Shape");
                if (ImGui::Combo("SoftBody Shape", &sbs, sbShapes, IM_ARRAYSIZE(sbShapes))) {
                    obj->softbody.shape = static_cast<SoftBodyShape>(sbs);
                    sbRebuild = true;
                }
                int maxRes = (obj->softbody.shape == SoftBodyShape::JellyCube || obj->softbody.shape == SoftBodyShape::JellySphere) ? 7 : 28;
                sbRebuild |= Studio::whole("Resolution", &obj->softbody.resolution, 2, maxRes);
                sbRebuild |= ImGui::DragFloat("Mass (kg)", &obj->softbody.mass, 0.25f, 0.2f, 200.0f);

                sbLiveUpdate |= Studio::number("Elastic Stiffness", &obj->softbody.stiffness, 0.01f, 1.0f);
                if (obj->softbody.shape == SoftBodyShape::JellyCube || obj->softbody.shape == SoftBodyShape::JellySphere) {
                    sbLiveUpdate |= Studio::number("Jiggle / Shape Match", &obj->softbody.poseMatch, 0.0f, 1.0f);
                    sbLiveUpdate |= Studio::number("Volume Preserve", &obj->softbody.volumePreserve, 0.0f, 40.0f);
                    sbLiveUpdate |= Studio::number("Internal Pressure", &obj->softbody.pressure, 0.0f, 600.0f);
                }
                sbLiveUpdate |= Studio::number("Damping", &obj->softbody.damping, 0.0f, 0.35f);
                sbLiveUpdate |= Studio::number("Friction", &obj->softbody.friction, 0.0f, 1.0f);

                ImGui::Separator();
                Studio::number("Jelly Opacity", &obj->softbody.opacity, 0.15f, 1.0f);
                if (obj->softbody.opacity < 0.985f) {
                    Studio::number("Subsurface Glow", &obj->softbody.sssStrength, 0.0f, 2.5f);
                }

                if (obj->softbody.shape == SoftBodyShape::Cloth) {
                    const char* cPins[] = { "None (Free)", "2 Top Corners", "Top Edge", "4 Corners (Trampoline)", "Perimeter Frame" };
                    int cp = std::clamp(obj->softbody.pinMode, 0, 4);
                    Studio::seek("Pin Mode");
                    if (ImGui::Combo("Pin Mode", &cp, cPins, IM_ARRAYSIZE(cPins))) {
                        obj->softbody.pinMode = cp;
                        sbRebuild = true;
                    }
                } else if (obj->softbody.shape == SoftBodyShape::Rope) {
                    const char* rPins[] = { "Free", "Top End", "Both Ends" };
                    int rp = std::clamp(obj->softbody.pinMode, 0, 2);
                    Studio::seek("Pin Mode");
                    if (ImGui::Combo("Pin Mode", &rp, rPins, IM_ARRAYSIZE(rPins))) {
                        obj->softbody.pinMode = rp;
                        sbRebuild = true;
                    }
                } else {
                    bool pinBase = (obj->softbody.pinMode == 4 || obj->softbody.pinMode == 1);
                    if (Studio::toggle("Pin Bottom Base (Tabletop Jell-O)", &pinBase)) {
                        obj->softbody.pinMode = pinBase ? 4 : 0;
                        sbRebuild = true;
                    }
                }
                if (Studio::toggle("Self Collision", &obj->softbody.selfCollision)) sbRebuild = true;

                if (sbRebuild) {
                    world.rebuildSoftBody(*obj);
                } else if (sbLiveUpdate && obj->softbody.btSoft) {
                    btSoftBody* psb = obj->softbody.btSoft;
                    if (psb->m_materials.size() > 0) {
                        psb->m_materials[0]->m_kLST = obj->softbody.stiffness;
                        psb->m_materials[0]->m_kAST = obj->softbody.stiffness;
                        psb->m_materials[0]->m_kVST = obj->softbody.stiffness;
                    }
                    psb->m_cfg.kMT = obj->softbody.poseMatch;
                    psb->m_cfg.kVC = obj->softbody.volumePreserve;
                    psb->m_cfg.kPR = obj->softbody.pressure;
                    psb->m_cfg.kDP = obj->softbody.damping;
                    psb->m_cfg.kDF = obj->softbody.friction;
                    psb->activate(true);
                }

                if (ImGui::Button("Reset SoftBody Mesh")) world.rebuildSoftBody(*obj);
                ImGui::SameLine();
                if (ImGui::Button("Remove SoftBody")) world.disableSoftBody(*obj);
            }

            if (obj->forceField.enabled && Studio::group("Physics Force Field")) {
                const char* ffTypes[] = { "Directional Wind", "Radial Attractor (Magnet)", "Radial Repulsor", "Vortex Swirl" };
                int fft = static_cast<int>(obj->forceField.type);
                Studio::seek("Field Type");
                if (ImGui::Combo("Field Type", &fft, ffTypes, IM_ARRAYSIZE(ffTypes))) {
                    obj->forceField.type = static_cast<ForceFieldType>(fft);
                }
                Studio::number("Strength", &obj->forceField.strength, -60.0f, 60.0f);
                Studio::number("Radius (m)", &obj->forceField.radius, 1.0f, 50.0f);
                Studio::seek("Axis / Wind Dir");
                ImGui::DragFloat3("Axis / Wind Dir", &obj->forceField.direction[0], 0.05f);
                Studio::toggle("Affect SoftBodies", &obj->forceField.affectSoftBodies);
                Studio::toggle("Affect RigidBodies", &obj->forceField.affectRigidBodies);
                Studio::toggle("Affect Player", &obj->forceField.affectCharacter);
                if (ImGui::Button("Remove Force Field")) obj->forceField.enabled = false;
            }

            if (obj->joint.enabled && Studio::group("Physics Joint")) {
                bool jChanged = false;
                const char* jTypes[] = { "None", "Point2Point", "Hinge", "ConeTwist" };
                int jt = static_cast<int>(obj->joint.type);
                Studio::seek("Joint Type");
                if (ImGui::Combo("Joint Type", &jt, jTypes, IM_ARRAYSIZE(jTypes))) {
                    obj->joint.type = static_cast<JointType>(jt);
                    jChanged = true;
                }
                const SceneObject* tgt = world.findById(obj->joint.connectedObjectId);
                Studio::seek("Connected Body");
                if (ImGui::BeginCombo("Connected Body", tgt ? tgt->name.c_str() : "(None)")) {
                    if (ImGui::Selectable("(None)", obj->joint.connectedObjectId == 0)) {
                        obj->joint.connectedObjectId = 0;
                        jChanged = true;
                    }
                    for (const auto& cand : world.getObjects()) {
                        if (cand.id == obj->id || !cand.rigidbody.enabled) continue;
                        if (ImGui::Selectable(cand.name.c_str(), obj->joint.connectedObjectId == cand.id)) {
                            obj->joint.connectedObjectId = cand.id;
                            jChanged = true;
                        }
                    }
                    ImGui::EndCombo();
                }
                jChanged |= ImGui::DragFloat3("Anchor", &obj->joint.anchor[0], 0.02f);
                jChanged |= ImGui::DragFloat3("Connected Anchor", &obj->joint.connectedAnchor[0], 0.02f);
                jChanged |= ImGui::DragFloat3("Axis", &obj->joint.axis[0], 0.05f);
                jChanged |= ImGui::DragFloat("Low / Swing2", &obj->joint.limitLow, 0.05f, -3.14f, 3.14f);
                jChanged |= ImGui::DragFloat("High / Swing1", &obj->joint.limitHigh, 0.05f, -3.14f, 3.14f);
                if (obj->joint.type == JointType::ConeTwist) {
                    jChanged |= ImGui::DragFloat("Twist Limit", &obj->joint.twistLimit, 0.05f, 0.0f, 3.14f);
                }
                jChanged |= Studio::toggle("Disable Linked Collisions", &obj->joint.disableCollision);
                if (jChanged) {
                    world.removeConstraintsForObject(obj->id);
                    world.rebuildConstraints();
                }
                if (ImGui::Button("Remove Joint")) {
                    world.removeConstraintsForObject(obj->id);
                    obj->joint.enabled = false;
                }
            }

            if (obj->ui.enabled && Studio::group("UI element")) {
                const char* uTypes[] = { "Panel", "Text", "Image", "Button", "ProgressBar" };
                int ut = static_cast<int>(obj->ui.type);
                Studio::seek("UI Type");
                if (ImGui::Combo("UI Type", &ut, uTypes, IM_ARRAYSIZE(uTypes))) obj->ui.type = static_cast<UIElementType>(ut);

                const char* uAnchors[] = { "TopLeft", "TopCenter", "TopRight", "MiddleLeft", "Center", "MiddleRight", "BottomLeft", "BottomCenter", "BottomRight" };
                int ua = static_cast<int>(obj->ui.anchor);
                Studio::seek("Anchor");
                if (ImGui::Combo("Anchor", &ua, uAnchors, IM_ARRAYSIZE(uAnchors))) obj->ui.anchor = static_cast<UIAnchor>(ua);

                Studio::toggle("Visible", &obj->ui.visible);
                ImGui::SameLine();
                ImGui::SetNextItemWidth(100.0f);
                Studio::seek("Z-Order");
                ImGui::DragInt("Z-Order", &obj->ui.zOrder, 1);

                Studio::seek("Pos Offset (px)");
                ImGui::DragFloat2("Pos Offset (px)", &obj->ui.pos[0], 1.0f);
                Studio::seek("Size (px)");
                ImGui::DragFloat2("Size (px)", &obj->ui.size[0], 1.0f, 0.0f, 4096.0f);

                if (obj->ui.type == UIElementType::Text || obj->ui.type == UIElementType::Button || obj->ui.type == UIElementType::ProgressBar) {
                    char txtBuf[256] = {};
                    std::strncpy(txtBuf, obj->ui.text.c_str(), sizeof(txtBuf) - 1);
                    Studio::seek("Text");
                    if (ImGui::InputTextMultiline("Text", txtBuf, sizeof(txtBuf), ImVec2(0, 52))) obj->ui.text = txtBuf;
                    Studio::number("Font Size", &obj->ui.fontSize, 8.0f, 96.0f);
                    const char* uAligns[] = { "Left", "Center", "Right" };
                    int ual = static_cast<int>(obj->ui.textAlign);
                    Studio::seek("Text Align");
                    if (ImGui::Combo("Text Align", &ual, uAligns, IM_ARRAYSIZE(uAligns))) obj->ui.textAlign = static_cast<UITextAlign>(ual);
                    Studio::seek("Text Color");
                    ImGui::ColorEdit4("Text Color", &obj->ui.textColor[0]);
                }
                if (obj->ui.type == UIElementType::Image) {
                    renderTexturePicker("UI Image Texture", obj->ui.texturePath, project);
                    Studio::seek("Image Tint");
                    ImGui::ColorEdit4("Image Tint", &obj->ui.textColor[0]);
                }
                if (obj->ui.type != UIElementType::Text && obj->ui.type != UIElementType::Image) {
                    Studio::seek("Background Color");
                    ImGui::ColorEdit4("Background Color", &obj->ui.bgColor[0]);
                }
                if (obj->ui.type == UIElementType::Button || obj->ui.type == UIElementType::ProgressBar) {
                    ImGui::ColorEdit4(obj->ui.type == UIElementType::Button ? "Hover/Click Color" : "Fill Color", &obj->ui.fillColor[0]);
                }
                if (obj->ui.type == UIElementType::ProgressBar) {
                    Studio::number("Progress Value", &obj->ui.value, 0.0f, 1.0f);
                }
                if (obj->ui.type != UIElementType::Text) {
                    Studio::seek("Border Color");
                    ImGui::ColorEdit4("Border Color", &obj->ui.borderColor[0]);
                    Studio::number("Border Width", &obj->ui.borderWidth, 0.0f, 10.0f);
                    Studio::number("Corner Radius", &obj->ui.cornerRadius, 0.0f, 48.0f);
                }
                if (ImGui::Button("Remove UIElement")) obj->ui.enabled = false;
            }

            ImGui::Separator();
            if (ImGui::Button("+ Add Component", ImVec2(-1, 0))) ImGui::OpenPopup("AddComponentPopup");
            if (ImGui::BeginPopup("AddComponentPopup")) {
                if (!obj->mesh.enabled && ImGui::MenuItem("Mesh renderer")) {
                    pushUndo(world);
                    obj->mesh.enabled = true;
                    if (obj->mesh.shape == ObjectShape::Empty) obj->mesh.shape = ObjectShape::Box;
                }
                if (!obj->collider.enabled && ImGui::MenuItem("Collider")) {
                    pushUndo(world);
                    obj->collider.enabled = true;
                    obj->collider.shape = (obj->mesh.shape == ObjectShape::CustomModel) ? ColliderShape::Mesh : ColliderShape::Box;
                    world.rebuildPhysicsBody(*obj);
                }
                if (!obj->rigidbody.enabled && ImGui::MenuItem("Rigidbody")) {
                    pushUndo(world);
                    float defMass = (obj->mesh.shape == ObjectShape::Plane) ? 0.0f : 1.0f;
                    world.enablePhysics(*obj, defMass);
                }
                if (!obj->joint.enabled && ImGui::MenuItem("Physics Joint")) {
                    pushUndo(world);
                    obj->joint.enabled = true;
                }
                if (!obj->audio.enabled && ImGui::MenuItem("Audio source")) {
                    pushUndo(world);
                    obj->audio.enabled = true;
                }
                if (!obj->particles.enabled && ImGui::MenuItem("Particle system")) {
                    pushUndo(world);
                    obj->particles.enabled = true;
                }
                if (!obj->light.enabled && ImGui::MenuItem("Light")) {
                    pushUndo(world);
                    obj->light.enabled = true;
                }
                if (!obj->script.enabled && ImGui::MenuItem("Lua script")) {
                    pushUndo(world);
                    obj->script.enabled = true;
                    auto scripts = project.listAssets("Scripts");
                    if(obj->script.scriptPath.empty() && scripts.empty()){openNewScriptModal=true;attachScriptId=obj->id;}
                }
                if (!obj->camera.enabled && ImGui::MenuItem("Camera")) {
                    pushUndo(world);
                    obj->camera.enabled = true;
                }
                if (!obj->character.enabled && ImGui::MenuItem("Character controller")) {
                    pushUndo(world);
                    world.enableCharacterController(*obj);
                }
                if (!obj->ui.enabled && ImGui::MenuItem("UI Element")) {
                    pushUndo(world);
                    obj->ui.enabled = true;
                }
                if (!obj->softbody.enabled && ImGui::MenuItem("SoftBody (Jelly / Cloth / Rope)")) {
                    pushUndo(world);
                    obj->collider.enabled = false;
                    obj->collider.shape = ColliderShape::None;
                    world.enableSoftBody(*obj, SoftBodyShape::JellyCube);
                }
                if (!obj->forceField.enabled && ImGui::MenuItem("Physics Force Field")) {
                    pushUndo(world);
                    obj->forceField.enabled = true;
                }
                ImGui::EndPopup();
            }
        }
    }
}

void EditorUI::renderBottomDock(RenderSystem& renderer, LuaEngine& lua, ProjectManager& project,
                                World& world, Camera& camera, float x, float y, float w, float h) {
    renderPalette(world,renderer,camera);
    if(auto* environment=renderer.getEnvironment()){
        if(ImGui::Begin("Materials")){
            glass.floatingPanel();
            const auto& swatches = environment->swatches();
            static ImGuiTextFilter filter;
            Studio::filter("##materialFilter","Search materials",filter,std::min(208.f*uiScale,ImGui::GetContentRegionAvail().x));
            if (ImGui::IsItemHovered()) ImGui::SetTooltip("Filter by material name");
            if(ImGui::GetWindowWidth()>380*uiScale){
                ImGui::SameLine(0,16);ImGui::AlignTextToFramePadding();
                ImGui::TextDisabled("%zu materials",swatches.size());
            }
            if(ImGui::GetWindowWidth()>720*uiScale){
                ImGui::SameLine(0,16);
                ImGui::TextDisabled("Drag onto a mesh or double-click to apply");
            }
            ImGui::Spacing();
            ImGui::BeginChild("Surface library");
            const float size = 112.f * uiScale;
            const float gap = ImGui::GetStyle().ItemSpacing.x;
            const int columns = std::max(1,int((ImGui::GetContentRegionAvail().x+gap)/(size+gap)));
            int index=0;
            for (const auto& swatch : swatches) {
                if (!filter.PassFilter(swatch.name.c_str())) continue;
                if (index++ % columns) ImGui::SameLine();
                ImGui::PushID(swatch.name.c_str());
                ImGui::BeginGroup();
                ImVec2 origin = ImGui::GetCursorScreenPos();
                ImGui::InvisibleButton("##swatch",{size,size},ImGuiButtonFlags_EnableNav);
                if(preview=="TestMaterial" && index==1){
                    testSwatch={origin.x+size*.5f,origin.y+size*.5f};
                    testMaterial=swatch.name;
                }
                ImDrawList* dl=ImGui::GetWindowDrawList();
                ImVec2 edge{origin.x+size,origin.y+size};
                dl->AddImageRounded((ImTextureID)swatch.thumbnail,origin,edge,{0,0},{1,1},IM_COL32_WHITE,8);
                auto* selected=world.findById(getSelectedObjectId());
                bool used=selected && selected->mesh.materialOverride==swatch.name;
                dl->AddRect(origin,edge,used?Studio::accent:ImGui::IsItemHovered()?Studio::label:Studio::stroke,8,0,used?1.5f:1.f);
                if(ImGui::BeginDragDropSource()){
                    ImGui::SetDragDropPayload("FLUX_PBR",swatch.name.c_str(),swatch.name.size()+1);
                    ImGui::Image(static_cast<ImTextureID>(swatch.thumbnail),{96,96});
                    ImGui::TextUnformatted(swatch.name.c_str());
                    ImGui::EndDragDropSource();
                }
                if(ImGui::IsItemHovered() && ImGui::IsMouseDoubleClicked(0)) {
                    if(selected && selected->mesh.enabled)applySurface(*selected,swatch.name);
                    else notice("Select a mesh or drop a material directly in the scene");
                }
                auto label = std::to_string(swatch.size/1024) + "K";
                ImVec2 tag = ImGui::CalcTextSize(label.c_str());
                dl->AddRectFilled(origin, ImVec2(origin.x+tag.x+8,origin.y+tag.y+4), IM_COL32(18,19,21,210));
                dl->AddText(ImVec2(origin.x+4,origin.y+2), IM_COL32_WHITE,label.c_str());
                std::string shortName=swatch.name;
                std::replace(shortName.begin(),shortName.end(),'_',' ');
                if (ImGui::CalcTextSize(shortName.c_str()).x>size) {
                    while (shortName.size()>2 && ImGui::CalcTextSize(shortName.c_str()).x>size-18)
                        shortName.pop_back();
                    shortName+="...";
                }
                ImGui::TextUnformatted(shortName.c_str());
                ImGui::EndGroup();
                if (ImGui::IsItemHovered()) {
                    ImGui::BeginTooltip();
                    ImGui::TextUnformatted(swatch.name.c_str());
                    ImGui::TextDisabled("Double-click to apply to the selected mesh");
                    ImGui::TextDisabled("%u x %u  /  BC7", swatch.size,swatch.size);
                    ImGui::Image(static_cast<ImTextureID>(swatch.thumbnail), ImVec2(176,176));
                    ImGui::EndTooltip();
                }
                ImGui::PopID();
            }
            if (!index) ImGui::TextDisabled("No matching material");
            ImGui::EndChild();
        }
        ImGui::End();
    }
    if(ImGui::Begin("Project")){glass.floatingPanel();renderProjectTab(project,world,renderer,lua);}
    auto contentDock=ImGui::GetWindowDockID();
    ImGui::End();
    if(contentDock)ImGui::SetNextWindowDockID(contentDock,ImGuiCond_FirstUseEver);
    if(ImGui::Begin("Shader Graph",nullptr,ImGuiWindowFlags_NoScrollWithMouse|ImGuiWindowFlags_NoScrollbar))
        {glass.floatingPanel();graphEditor.show(renderer,project,world.findById(getSelectedObjectId()),history,strong);}
    ImGui::End();
    if(ImGui::Begin("Lua")){glass.floatingPanel();scriptEditor.show(codeFont,project,lua,renderer);}
    ImGui::End();
    if(ImGui::Begin("Shaders")){glass.floatingPanel();shaderEditor.show(codeFont,project,lua,renderer);}
    ImGui::End();
    if(ImGui::Begin("API")){glass.floatingPanel();renderDocsTab();}
    ImGui::End();
    if(ImGui::Begin("Console")){
            glass.floatingPanel();
            if (ImGui::Button("Clear")) lua.clearLog();
            ImGui::SameLine();
            if (ImGui::Button("Copy Log")) {
                std::string all;
                for (const auto& l : lua.getLog()) all += l + "\n";
                ImGui::SetClipboardText(all.c_str());
            }
            ImGui::SameLine();
            Studio::toggle("Errors Only", &consoleErrorsOnly);
            ImGui::Separator();
            ImGui::BeginChild("ConsoleLog", ImVec2(0, 0), true, ImGuiWindowFlags_HorizontalScrollbar);
            for (const auto& line : lua.getLog()) {
                bool isErr = (line.find("Error") != std::string::npos || line.find("Failed") != std::string::npos);
                if (consoleErrorsOnly && !isErr) continue;
                if (isErr) {
                    ImGui::TextColored(ImVec4(0.95f, 0.42f, 0.42f, 1.0f), "%s", line.c_str());
                } else if (line.rfind("[Build]", 0) == 0 || line.rfind("[Project]", 0) == 0) {
                    ImGui::TextColored(ImVec4(0.45f, 0.85f, 0.65f, 1.0f), "%s", line.c_str());
                } else if (line.rfind("[Play]", 0) == 0 || line.rfind("[Stop]", 0) == 0) {
                    ImGui::TextColored(ImVec4(0.95f, 0.78f, 0.40f, 1.0f), "%s", line.c_str());
                } else {
                    ImGui::TextUnformatted(line.c_str());
                }
            }
            if (ImGui::GetScrollY() >= ImGui::GetScrollMaxY()) ImGui::SetScrollHereY(1.0f);
            ImGui::EndChild();
    }
    ImGui::End();
    if(ImGui::Begin("Performance")){glass.floatingPanel();drawPerformance(renderer,world);}
    ImGui::End();
}

void EditorUI::renderProjectTab(ProjectManager& project, World& world, RenderSystem& renderer, LuaEngine& lua) {
    const bool narrow=ImGui::GetContentRegionAvail().x<750*uiScale;
    const char* names[]={"Models","Prefabs","Textures","Scripts","Scenes","Builds","Materials"};
    const Studio::Mark symbols[]={Studio::Mark::Box,Studio::Mark::Grid,Studio::Mark::Eye,Studio::Mark::Code,
        Studio::Mark::Layout,Studio::Mark::Build,Studio::Mark::Material};
    ImGui::BeginChild("Folders",{narrow?116.f:144.f*uiScale,0});
    for(int n:{6,4,0,1,2,3,5}){
        auto a=ImGui::GetCursorScreenPos();
        auto* dl=ImGui::GetWindowDrawList();
        bool active=projectSubFolder==n;
        if(ImGui::InvisibleButton(names[n],{-1,26*uiScale},ImGuiButtonFlags_EnableNav)){
            projectSubFolder=n;assetSearchFilter[0]=0;
        }
        float t=Studio::ease(ImGui::GetItemID()^164u,ImGui::IsItemHovered()?1.f:0.f);
        dl->AddRectFilled(a,ImGui::GetItemRectMax(),active?IM_COL32(56,189,248,27):IM_COL32(255,255,255,int(t*16)),8);
        Studio::glyph(dl,symbols[n],{a.x+6,a.y+13*uiScale-8},16,active?Studio::accent:Studio::muted);
        dl->AddText({a.x+28,a.y+13*uiScale-ImGui::GetFontSize()*.5f},active?Studio::accent:Studio::label,names[n]);
    }
    ImGui::EndChild();
    ImGui::SameLine();
    ImGui::BeginChild("Files",{0,0});
    if(projectSubFolder!=5){
        ImGui::SetNextItemWidth(narrow?110.f:170.f*uiScale);
        ImGui::InputTextWithHint("##AssetSearch","Search files",assetSearchFilter,sizeof(assetSearchFilter),ImGuiInputTextFlags_EscapeClearsAll);
        ImGui::SameLine();
        if(ImGui::Button(assetViewGrid?"List":"Grid"))assetViewGrid=!assetViewGrid;
        if(!narrow && assetViewGrid){
            ImGui::SameLine();
            ImGui::SetNextItemWidth(86*uiScale);
            Studio::number("##size",&assetThumbnailSize,48,128,"%.0f px");
        }
        ImGui::SameLine(0,12);
    }
    struct AssetItem {
        std::string name;
        std::string fullPath;
        uint32_t texId = 0;
        const char* payloadType = nullptr;
        std::function<void()> onDoubleClick = nullptr;
    };
    std::vector<AssetItem> items;

    if(projectSubFolder==6){
        if(ImGui::Button("Shader Graph"))ImGui::SetWindowFocus("Shader Graph");
        if(!narrow){
            ImGui::SameLine(0,12);ImGui::TextDisabled("Drag onto a mesh or double-click to edit");
        }
        for(const auto& f:project.listAssets("Materials")){
            if(!MaterialGraph::validFile(f))continue;
            AssetItem item;
            item.name=item.fullPath=f;item.payloadType="FLUX_MATERIAL";
            item.onDoubleClick=[this,f](){graphEditor.open(f);};
            items.push_back(std::move(item));
        }
    }else if(projectSubFolder==0){
        if (ImGui::Button("+ Import 3D Model...")) {
            modalInputBuf[0]=0;
            openImportModelModal = true;
        }
        if(!narrow)ImGui::SameLine();
        if(!narrow)ImGui::TextDisabled("(Drag to Scene/Hierarchy or Double-Click to spawn)");

        auto addModel = [&](const std::string& p) {
            AssetItem item;
            item.name = fs::u8path(p).filename().u8string();
            item.fullPath = p;
            item.texId = renderer.getOrRenderModelThumbnail(p);
            item.payloadType = "FLUX_ASSET_MODEL";
            item.onDoubleClick = [&, p, item]() {
                pushUndo(world);
                auto* o = world.createObject(fs::u8path(item.name).stem().u8string(), ObjectShape::CustomModel,
                    glm::vec3(0.0f, 1.5f, 0.0f), glm::vec3(1.0f));
                if (o) {
                    o->mesh.modelPath = p;
                    world.rebuildPhysicsBody(*o);
                    o->mesh.albedo = glm::vec3(1.0f);
                    selectionType = HierarchySelection::SceneObject;
                    selectedObjectId = o->id;
                }
            };
            items.push_back(item);
        };


        for (const auto& f : project.listAssets("Models")) {
            if(modelFile(f))addModel(project.getModelsDir()+"/"+f);
        }
    } else if (projectSubFolder == 1) { // Prefabs
        if (ImGui::Button("+ Save Selected as Prefab")) {
            if (selectedObjectId != 0) {
                auto* obj = world.findById(selectedObjectId);
                if (obj) {
                    std::strncpy(prefabNameBuf, (obj->name + ".fluxprefab").c_str(), sizeof(prefabNameBuf) - 1);
                    prefabTargetObjId = obj->id;
                    openSavePrefabModal = true;
                }
            } else {
                lua.appendLog("[Prefab] Select an object in Hierarchy first to save it as a prefab.");
            }
        }
        if(!narrow)ImGui::SameLine();
        if(!narrow)ImGui::TextDisabled("(Drag to Scene/Hierarchy or Double-Click to instantiate)");

        for (const auto& f : project.listAssets("Prefabs")) {
            std::string p = project.getPrefabsDir() + "/" + f;
            AssetItem item;
            item.name = f;
            item.fullPath = p;
            item.texId = renderer.getOrRenderPrefabThumbnail(p, world);
            item.payloadType = "FLUX_ASSET_PREFAB";
            item.onDoubleClick = [&, p]() {
                pushUndo(world);
                auto* spawned = project.instantiatePrefab(p, world, glm::vec3(0.0f, 1.0f, 0.0f));
                if (spawned) {
                    selectionType = HierarchySelection::SceneObject;
                    selectedObjectId = spawned->id;
                }
            };
            items.push_back(item);
        }
    } else if (projectSubFolder == 2) { // Textures
        if (ImGui::Button("+ Import Texture...")) {
            std::string picked = browseFileDialog(
                L"Images (*.png;*.jpg;*.jpeg;*.tga;*.bmp;*.ico)\0*.png;*.jpg;*.jpeg;*.tga;*.bmp;*.ico\0All Files\0*.*\0",
                L"Import Texture into Project");
            if (!picked.empty()) {
                std::string destination,error;
                if(project.importAsset(picked,ProjectManager::AssetKind::Texture,destination,error))lua.appendLog("[Project] Imported texture: "+destination);
                else {notice(error);lua.appendLog("[Project Error] "+error);}
            }
        }
        if(!narrow)ImGui::SameLine();
        if(!narrow)ImGui::TextDisabled("(Drag onto Hierarchy object or Double-Click to assign to selection)");

        auto addTex = [&](const std::string& p) {
            AssetItem item;
            item.name = fs::u8path(p).filename().u8string();
            item.fullPath = p;
            item.texId = renderer.getOrLoadTexture2D(p,false);
            item.payloadType = "FLUX_ASSET_TEX";
            item.onDoubleClick = [&, p]() {
                if (selectedObjectId != 0) {
                    auto* o = world.findById(selectedObjectId);
                    if(o && o->mesh.enabled && o->mesh.shape!=ObjectShape::SetPiece){
                        history.edit(History::Properties(*o));history.finish();
                        o->mesh.materialOverride.clear();o->mesh.materialGraph.clear();
                        o->mesh.texturePath=p;o->mesh.albedo=glm::vec3(1);
                    }
                }
            };
            items.push_back(item);
        };

        for (const auto& f : project.listAssets("Textures")) {
            addTex(project.getTexturesDir() + "/" + f);
        }
    } else if (projectSubFolder == 3) { // Scripts
        if (ImGui::Button("+ New Script")) {
            std::strncpy(modalInputBuf, "my_script.lua", sizeof(modalInputBuf));
            openNewScriptModal = true;
        }
        if(!narrow)ImGui::SameLine();
        if(!narrow)ImGui::TextDisabled("(Drag onto object to attach, Double-Click to open code editor)");

        for (const auto& f : project.listAssets("Scripts")) {
            AssetItem item;
            item.name = f;
            item.fullPath = project.getScriptsDir() + "/" + f;
            item.texId = 0;
            item.payloadType = "FLUX_ASSET_SCRIPT";
            item.onDoubleClick = [&, f]() {
                openScriptInEditor(f, project, lua);
            };
            items.push_back(item);
        }
    } else if (projectSubFolder == 4) { // Scenes
        if(ImGui::Button("New scene"))requestScene(Intent::NewScene);
        ImGui::SameLine();if(ImGui::Button("Save as"))requestScene(Intent::SaveAs);
        ImGui::SameLine();ImGui::TextDisabled("Double-click to open");
        for (const auto& f : project.listAssets("Scenes")) {
            AssetItem item;
            item.name = f;
            item.fullPath = project.getScenesDir() + "/" + f;
            item.texId = 0;
            item.payloadType = nullptr;
            item.onDoubleClick = [&, f]() {
                requestScene(Intent::OpenScene,f);
            };
            items.push_back(item);
        }
    } else { // Builds
        if (ImGui::Button("Build game")) {
            buildDialog(project);
        }
        ImGui::SameLine();
        if (ImGui::Button("Open builds folder")) {
            std::error_code ec;
            fs::create_directories(fs::u8path(project.getBuildsDir()), ec);
            openInExplorer(project.getBuildsDir());
        }
        ImGui::Separator();
        std::string bDir = project.getBuildsDir();
        if (fs::exists(fs::u8path(bDir))) {
            for (const auto& entry : fs::directory_iterator(fs::u8path(bDir))) {
                std::string fname = entry.path().filename().u8string();
                if (ImGui::Selectable(fname.c_str(), false, ImGuiSelectableFlags_AllowDoubleClick) && ImGui::IsMouseDoubleClicked(0)) {
                    openInExplorer(entry.path().u8string());
                }
            }
        }
    }

    if(projectSubFolder!=5){
        ImGui::Spacing();
        ImGui::BeginChild("##assets");
        float w=ImGui::GetContentRegionAvail().x;
        float thumb=assetThumbnailSize;
        int cols=assetViewGrid?std::max(1,int((w+8)/(std::max(thumb,132.f)+8))):1;
        float width=std::max(1.f,std::floor((w+8)/cols)-8);
        float h=assetViewGrid?thumb+25:32;
        int matches=0;
        const auto search=toLowerUtf8(assetSearchFilter);
        for(auto& file:items){
            if(!search.empty() && toLowerUtf8(file.name).find(search)==std::string::npos)continue;
            if(matches++%cols)ImGui::SameLine(0,8);
            ImGui::PushID(file.name.c_str());
            auto pos=ImGui::GetCursorScreenPos();
            ImGui::InvisibleButton("##file",{width,h},ImGuiButtonFlags_EnableNav);
            bool hover=ImGui::IsItemHovered();
            if(ImGui::IsItemVisible()){
                if(projectSubFolder==6)file.texId=renderer.materialThumbnail(file.name);
                auto* dl=ImGui::GetWindowDrawList();
                ImVec2 end(pos.x+width,pos.y+h);
                float fade=Studio::ease(ImGui::GetItemID()^123u,hover?1.f:0.f);
                dl->AddRectFilled(pos,end,Studio::mix(IM_COL32(26,27,32,214),IM_COL32(34,44,55,235),fade),12);
                dl->AddRect(pos,end,Studio::mix(Studio::stroke,Studio::accent,fade*.65f),12);
                float sz=assetViewGrid?std::min(width,thumb):26;
                ImVec2 a(pos.x+(assetViewGrid?(width-sz)*.5f:3),pos.y+(assetViewGrid?0.f:3.f));
                ImVec2 b(a.x+sz,a.y+sz);
                if(file.texId)dl->AddImageRounded((ImTextureID)file.texId,a,b,{0,1},{1,0},IM_COL32_WHITE,5);
                else{
                    dl->AddRectFilled(a,b,IM_COL32(41,42,46,255),5);
                    const char* tag=projectSubFolder==3?"lua":projectSubFolder==4?"3D":"...";
                    auto label=ImGui::CalcTextSize(tag);
                    dl->AddText({a.x+(sz-label.x)*.5f,a.y+(sz-label.y)*.5f},Studio::accent,tag);
                }
                std::string label=assetViewGrid?fs::u8path(file.name).stem().u8string():file.name;
                ImVec2 start(assetViewGrid?pos.x+std::max(6.f,.5f*(width-ImGui::CalcTextSize(label.c_str()).x)):b.x+10,assetViewGrid?pos.y+thumb+3:pos.y+6);
                ImGui::RenderTextEllipsis(dl,start,end,end.x-3,label.c_str(),nullptr,nullptr);
            }
            if(file.payloadType && ImGui::BeginDragDropSource()){
                ImGui::SetDragDropPayload(file.payloadType,file.fullPath.c_str(),file.fullPath.size()+1);
                if(file.texId)ImGui::Image((ImTextureID)file.texId,{64,64},{0,1},{1,0});
                ImGui::TextUnformatted(file.name.c_str());
                ImGui::EndDragDropSource();
            }
            if(hover && ImGui::IsMouseDoubleClicked(0) && file.onDoubleClick)file.onDoubleClick();
            if(ImGui::IsItemHovered(ImGuiHoveredFlags_DelayNormal))ImGui::SetTooltip("%s",file.name.c_str());
            ImGui::PopID();
        }
        if(!matches)ImGui::TextDisabled("%s",search.empty()?"This folder is empty":"No matching files");
        ImGui::EndChild();
    }
    ImGui::EndChild();
}

void EditorUI::renderDocsTab() {
    ImGui::BeginChild("API reference");
    if (codeFont) ImGui::PushFont(codeFont);
    ImGui::PushTextWrapPos(std::max(200.0f, ImGui::GetContentRegionAvail().x - 10.0f));

    if (ImGui::CollapsingHeader("Lua 5.4: Жизненный цикл, self и коллизии", ImGuiTreeNodeFlags_DefaultOpen)) {
        ImGui::TextWrapped(
            "function onStart(self)            -- старт объекта (Play)\n"
            "function onUpdate(self, dt)       -- каждый кадр (dt в сек)\n"
            "function onCollision(self, other) -- столкновение (Rigidbody)\n\n"
            "Методы self / other:\n"
            "  self.id, self.name\n"
            "  self.setPosition(x, y, z) / self.move(dx, dy, dz)\n"
            "  local x, y, z = self.getPosition()\n"
            "  self.setRotation(rx, ry, rz) / self.rotate(rx, ry, rz)\n"
            "  local rx, ry, rz = self.getRotation()\n"
            "  self.setScale(sx, sy, sz) / self.getScale()\n"
            "  local fx, fy, fz = self.getForward()\n"
            "  self.applyImpulse(x, y, z)\n"
            "  self.setColor(r, g, b)\n"
            "  self.setEmission(r, g, b, strength)\n"
            "  self.setActive(true/false) / self.destroy()"
        );
    }

    if (ImGui::CollapsingHeader("Lua 5.4: Физика, Желе, Силовые Поля и Взрывы", ImGuiTreeNodeFlags_DefaultOpen)) {
        ImGui::TextWrapped(
            "В режиме Play (CharacterController):\n"
            "  ПКМ (держать) = схватить RigidBody / Рэгдолл / Желе (тянется за угол!)\n"
            "  Колесо мыши = дистанция захвата | ЛКМ = бросить предмет\n"
            "  E = выстрелить физическим шаром | Q = ударная волна (взрыв) | G = спавн Желе\n\n"
            "Lua API физики и мягких тел:\n"
            "  local jId = scene.spawnJelly(x, y, z, [isSphere=false], [size=1.6])\n"
            "  local cId = scene.spawnCloth(x, y, z, [trampoline=false])\n"
            "  local rId = scene.spawnRope(x, y, z, [length=3.5])\n"
            "  local rdId = scene.spawnRagdoll(x, y, z)\n"
            "  physics.explode(x, y, z, [radius=8], [force=28])\n"
            "  physics.applyForceAt(wx, wy, wz, fx, fy, fz, [radius=2.5])\n"
            "  softbody.setStiffness(idOrName, 0.05..1) / softbody.setPoseMatch(id, 0..1)\n"
            "  softbody.setPressure(id, val) / softbody.setOpacity(id, alpha)\n"
            "  softbody.addVelocity(id, vx, vy, vz) / softbody.reset(id)"
        );
    }

    if (ImGui::CollapsingHeader("Lua 5.4: Модули scene, light, camera, input")) {
        ImGui::TextWrapped(
            "scene.spawnBox(name, x, y, z, size, mass)\n"
            "scene.spawnSphere(name, x, y, z, diameter, mass)\n"
            "scene.spawnModel(name, path, x, y, z, scale)\n"
            "local rdId = scene.spawnRagdoll(x, y, z)\n"
            "local heldId = scene.getGrabbedObject() / scene.releaseGrab()\n"
            "local id = scene.find(name)\n"
            "local objects = scene.findAll(name)  -- objects with the same methods as self\n"
            "local x, y, z, dx, dy, dz = camera.getViewRay()\n"
            "local hit = physics.raycast(x, y, z, dx, dy, dz, distance)\n"
            "scene.decal(x, y, z, nx, ny, nz, size, seconds, r, g, b, [ownerId])\n"
            "camera.setFlashlight(bool) / camera.setViewModel(pose)\n"
            "scene.destroy(name) / scene.setActive(name, bool)\n"
            "scene.setPosition(name, x, y, z) / scene.getPosition(name)\n"
            "scene.setRotation(name, rx, ry, rz) / scene.getRotation(name)\n"
            "scene.setScale(name, sx, sy, sz) / scene.getScale(name)\n"
            "scene.setColor(name, r, g, b)\n"
            "scene.applyImpulse(name, ix, iy, iz)\n"
            "scene.setGravity(x, y, z) / scene.clearDynamic()\n"
            "scene.loadScene('Level2.fluxscene')\n\n"
            "light.setPosition(x, y, z) / light.setColor(r, g, b) / light.setIntensity(val)\n\n"
            "local cx, cy, cz = camera.getPosition()\n"
            "camera.setPosition(x, y, z) / camera.setRotation(yaw, pitch) / camera.lookAt(x, y, z)\n"
            "camera.setFov(deg) / camera.setRoll(deg) / camera.setNearFar(near, far)\n"
            "camera.shake(intensity, decay)\n"
            "camera.addEffect('bloom'/'vignette'/'chromatic'/'grain'/'fisheye'/'colorgrading'/'pixelate'/'letterbox'/'nightvision'/'sharpen'/'radialblur', intensity, [p1, p2])\n"
            "camera.setEffect(name, intensity, enabled) / camera.clearEffects()\n\n"
            "input.isKeyDown('W') / input.isMouseDown(0) -- 0=LMB, 1=RMB, 2=MMB\n"
            "input.setCursorLocked(bool) / input.isCursorLocked()\n"
            "print('Msg', 123)"
        );
    }

    if (ImGui::CollapsingHeader("Lua 5.4: Кастомный внутриигровой UI (модуль ui, НЕ ImGui)", ImGuiTreeNodeFlags_DefaultOpen)) {
        ImGui::TextWrapped(
            "local w, h = ui.getScreenSize()\n"
            "local id = ui.createText('Текст', x, y, fontSize, r, g, b, a)\n"
            "local pid = ui.createPanel(x, y, w, h, r, g, b, a)\n"
            "local bid = ui.createButton('Кнопка', x, y, w, h, function(id) print('Click!') end)\n"
            "local bar = ui.createBar(x, y, w, h, value01, r, g, b)\n"
            "local img = ui.createImage('textures/awesomeface.png', x, y, w, h)\n"
            "local sceneUiId = ui.find('ИмяОбъектаИзИерархии')\n\n"
            "ui.setText(id, str) / ui.getText(id)\n"
            "ui.setPosition(id, x, y) / ui.setSize(id, w, h)\n"
            "ui.setAnchor(id, 'top-left'/'center'/'bottom-right'/...)\n"
            "ui.setAlign(id, 'left'/'center'/'right')\n"
            "ui.setColor(id, r, g, b, a) / ui.setFillColor(id, r, g, b, a)\n"
            "ui.setBorder(id, widthPx, r, g, b, a) / ui.setCornerRadius(id, px)\n"
            "ui.setFontSize(id, px) / ui.setValue(id, val01) / ui.setVisible(id, bool)\n"
            "ui.setOnClick(id, fn) / ui.isClicked(id) / ui.isHovered(id)\n"
            "ui.remove(id) / ui.clear()\n\n"
            "Для скриптов на UI-объектах сцены:\n"
            "  self.setUiText(str) / self.setUiValue(v) / self.setUiColor(r,g,b,a) / self.isUiClicked()\n"
            "  function onClick(self) print('Clicked!') end"
        );
    }

    if (ImGui::CollapsingHeader("GLSL: Доступные Uniform-переменные в шейдерах")) {
        ImGui::TextWrapped(
            "Общие: uTime, projection, view, model\n\n"
            "space_surface.frag:\n"
            "  lightPos, viewPos, lightColor, lightIntensity\n"
            "  albedo, roughness, metallic, emissionColor, emissionStrength, uvTiling\n"
            "  hasAlbedoMap, hasNormalMap, hasRoughnessMap, shadowsEnabled\n"
            "  albedoMap, normalMap, roughnessMap, shadowMap\n"
            "  uNumLights, uLightType[8], uLightPos[8], uLightDir[8], uLightColor[8]\n\n"
            "volumetric.frag:\n"
            "  depthTexture, shadowMap, invViewProj, lightSpaceMatrix\n"
            "  numSteps, scatteringG, fogDensity, volumetricIntensity\n"
            "  fogZoneEnabled, fogZoneCenter, fogZoneRadius, fogZoneDensity\n\n"
            "composite.frag:\n"
            "  sceneColor, volumetricTex, exposure, vignetteStrength, volumetricEnabled, fxaaEnabled"
        );
    }

    if (ImGui::CollapsingHeader("Пример: Реакция на столкновение (onCollision)")) {
        const char* snippet =
            "function onCollision(self, other)\n"
            "    print(self.name .. ' hit ' .. other.name)\n"
            "    self.setColor(0.9, 0.3, 0.2)\n"
            "    self.applyImpulse(0, 3.0, 0)\n"
            "end";
        ImGui::TextUnformatted(snippet);
        if (ImGui::Button("Copy Collision Example")) ImGui::SetClipboardText(snippet);
    }

    ImGui::PopTextWrapPos();
    if (codeFont) ImGui::PopFont();
    ImGui::EndChild();
}

void EditorUI::renderModals(ProjectManager& project, World& world, RenderSystem& renderer, LuaEngine& lua) {
    sceneDialogs(world,renderer,project,lua);
    if (openNewScriptModal || scriptEditor.createRequested) {
        ImGui::OpenPopup("New Lua script");openNewScriptModal=scriptEditor.createRequested=false;
        scriptError.clear();std::snprintf(modalInputBuf,sizeof(modalInputBuf),"Component.lua");
    }
    if(ImGui::BeginPopupModal("New Lua script",nullptr,ImGuiWindowFlags_AlwaysAutoResize)){
        ImGui::TextUnformatted("File name");
        ImGui::SetNextItemWidth(340);
        if(ImGui::IsWindowAppearing())ImGui::SetKeyboardFocusHere();
        bool enter=ImGui::InputText("##file",modalInputBuf,sizeof(modalInputBuf),
            ImGuiInputTextFlags_EnterReturnsTrue|ImGuiInputTextFlags_AutoSelectAll);
        ImGui::TextUnformatted("Template");ImGui::SetNextItemWidth(340);
        const char* items[]={"Component","Spin","Hover"};
        ImGui::Combo("##template",&scriptTemplate,items,3);
        auto* target=world.findById(attachScriptId);
        if(target)ImGui::Text("Attach to %s",target->name.c_str());
        if(!scriptError.empty())ImGui::TextColored({1,.55f,.5f,1},"%s",scriptError.c_str());
        if(ImGui::Button("Create",{164,0}) || enter){
            std::string file=modalInputBuf;
            if(fs::u8path(file).extension().empty())file+=".lua";
            if(modalInputBuf[0] && project.createNewScript(file,CodeEditor::initialText(scriptTemplate))){
                if(target){
                    history.edit(History::Properties(*target));
                    target->script.enabled=true;target->script.started=false;target->script.scriptPath=file;
                    history.finish();
                }
                attachScriptId=0;
                ImGui::CloseCurrentPopup();
                openScriptInEditor(file,project,lua);
            }else scriptError="Use a new, valid .lua file name";
        }
        ImGui::SameLine();
        if(ImGui::Button("Cancel",{-1,0}) || ImGui::IsKeyPressed(ImGuiKey_Escape,false)){
            attachScriptId=0;ImGui::CloseCurrentPopup();
        }
        ImGui::EndPopup();
    }

    if (openSavePrefabModal) { ImGui::OpenPopup("Save as Prefab"); openSavePrefabModal = false; }
    if (ImGui::BeginPopupModal("Save as Prefab", nullptr, ImGuiWindowFlags_AlwaysAutoResize)) {
        ImGui::InputText("Prefab File (.fluxprefab)", prefabNameBuf, sizeof(prefabNameBuf));
        if (ImGui::Button("Save Prefab", ImVec2(120, 0))) {
            if (prefabTargetObjId != 0) {
                if(project.savePrefab(prefabNameBuf,prefabTargetObjId,world))notice("Prefab saved");
                else notice("Could not save this prefab. Check the name and destination.");
                lua.appendLog("[Project] Saved prefab: " + std::string(prefabNameBuf));
            }
            ImGui::CloseCurrentPopup();
        }
        ImGui::SameLine();
        if (ImGui::Button("Cancel", ImVec2(80, 0))) ImGui::CloseCurrentPopup();
        ImGui::EndPopup();
    }

    if(publishTask.valid() && publishTask.wait_for(std::chrono::seconds(0))==std::future_status::ready){
        auto result=publishTask.get();
        lastBuildStatus=result.log;
        lua.appendLog("[Build] "+result.log);
        notice(result.ok?"Player build complete":"Build failed. See Console");
        if(!result.exe.empty() && revealBuild){
            auto folder=fs::u8path(result.exe).parent_path();
            if(result.ok && fs::is_regular_file(fs::u8path(folder.u8string()+".zip")))folder=folder.parent_path();
            openInExplorer(folder.u8string());
        }
        progress.reset();
    }
    if(openBuildModal){ImGui::OpenPopup("Build game");openBuildModal=false;}
    if(ImGui::IsPopupOpen("Build game"))ImGui::SetNextWindowSize({std::min(496.f*uiScale,ImGui::GetIO().DisplaySize.x-32),0},ImGuiCond_Always);
    if(ImGui::BeginPopupModal("Build game",nullptr,ImGuiWindowFlags_AlwaysAutoResize)){
        ImGui::PushFont(strong,20.f);ImGui::TextUnformatted("Windows player");ImGui::PopFont();
        ImGui::TextDisabled("x64    /    OpenGL    /    %s",project.getProject().name.c_str());
        ImGui::Spacing();ImGui::Separator();ImGui::Spacing();
        bool busy=publishTask.valid();
        ImGui::BeginDisabled(busy);
        auto input=[&](const char* label,char* value,size_t bytes){
            Studio::field(label);ImGui::InputText("##field",value,bytes);ImGui::PopID();
        };
        input("Game name",buildTitleBuf,sizeof(buildTitleBuf));
        input("Version",buildVersionBuf,sizeof(buildVersionBuf));
        input("Author",buildAuthorBuf,sizeof(buildAuthorBuf));
        Studio::field("First scene");
        if(ImGui::BeginCombo("##first",buildSettings.startupScene.c_str())){
            for(auto& sc:project.listAssets("Scenes")){
                if(fs::u8path(sc).extension()!=".fluxscene")continue;
                if(ImGui::Selectable(sc.c_str(),buildSettings.startupScene==sc))buildSettings.startupScene=sc;
            }
            ImGui::EndCombo();
        }
        ImGui::PopID();
        Studio::flag("Fullscreen",buildSettings.fullscreen);
        Studio::field("Resolution");
        int res[]={buildSettings.width,buildSettings.height};
        if(ImGui::InputInt2("##size",res)){
            buildSettings.width=std::clamp(res[0],320,8192);
            buildSettings.height=std::clamp(res[1],240,8192);
        }
        ImGui::PopID();
        Studio::field("Game icon");
        ImGui::SetNextItemWidth(-88*uiScale);
        ImGui::InputTextWithHint("##icon","Default",buildIconBuf,sizeof(buildIconBuf));
        ImGui::SameLine();
        if(ImGui::Button("Browse",{-1,0})){
            std::string picked=browseFileDialog(L"Icons & Images (*.ico;*.png;*.jpg)\0*.ico;*.png;*.jpg\0All Files\0*.*\0",L"Select game icon");
            if(!picked.empty())std::snprintf(buildIconBuf,sizeof(buildIconBuf),"%s",picked.c_str());
        }
        ImGui::PopID();
        Studio::toggle("Create ZIP for sharing",&buildSettings.makeZip);
        Studio::toggle("Open folder when finished",&revealBuild);
        ImGui::EndDisabled();
        ImGui::Spacing();ImGui::Separator();ImGui::Spacing();
        if(busy && progress){
            float percent=progress->load();
            ImGui::ProgressBar(percent,{-1.f,16});
            ImGui::TextDisabled("%s",buildSettings.makeZip && percent>=.65f?"Compressing the ZIP archive":"Copying game files");
        }else if(!lastBuildStatus.empty())ImGui::TextWrapped("%s",lastBuildStatus.c_str());
        else ImGui::TextWrapped("Saves the scene and creates %s in Builds.",
                                buildSettings.makeZip?"a game folder and ZIP":"a game folder");
        ImGui::Spacing();
        float half=(ImGui::GetContentRegionAvail().x-8)*.5f;
        ImGui::BeginDisabled(busy || buildTitleBuf[0]=='\0');
        bool publish=ImGui::Button("Build player",{half,0});
        ImGui::EndDisabled();
        ImGui::SameLine();
        if(ImGui::Button(busy?"Run in background":"Close",{-1,0}))ImGui::CloseCurrentPopup();
        if(publish){
            buildSettings.gameTitle=buildTitleBuf;buildSettings.version=buildVersionBuf;
            buildSettings.author=buildAuthorBuf;buildSettings.iconPath=buildIconBuf;
            if(!scriptEditor.saveAll(lua,renderer))lastBuildStatus=scriptEditor.lastError;
            else if(!shaderEditor.saveAll(lua,renderer))lastBuildStatus=shaderEditor.lastError;
            else if(graphEditor.dirty() && !graphEditor.save(project,renderer))
                lastBuildStatus=graphEditor.lastError.empty()?"Save your graph before building":graphEditor.lastError;
            else if(!project.saveScene(project.getProject().activeScene,world,renderer.getSettings())){
                lastBuildStatus="Could not save this scene";
            }else{
                history.markSaved();
                if(!project.saveBuildSettings(buildSettings))lua.appendLog("[Build] Cannot save build preferences");
                progress=std::make_shared<std::atomic<float>>(0.f);
                lastBuildStatus.clear();
                publishTask=std::async(std::launch::async,[copy=project,cfg=buildSettings,meter=progress]{
                    BuildReport result;
                    result.ok=copy.publish(cfg,result.exe,result.log,[&](float f){meter->store(f);});
                    return result;
                });
            }
        }
        ImGui::EndPopup();
    }

    if (openImportModelModal) { fileError.clear();ImGui::OpenPopup("Import 3D Model"); openImportModelModal = false; }
    if (ImGui::BeginPopupModal("Import 3D Model", nullptr, ImGuiWindowFlags_AlwaysAutoResize)) {
        ImGui::InputText("Model Path (.obj/.fbx/.gltf)", modalInputBuf, sizeof(modalInputBuf));
        ImGui::SameLine();
        if (ImGui::Button("Browse...##impmdl")) {
            std::string picked = browseFileDialog(
                L"3D Models (*.obj;*.fbx;*.gltf;*.glb;*.dae;*.3ds)\0*.obj;*.fbx;*.gltf;*.glb;*.dae;*.3ds\0All Files\0*.*\0",
                L"Select 3D Model");
            if (!picked.empty()) {
                std::strncpy(modalInputBuf, picked.c_str(), sizeof(modalInputBuf) - 1);
                modalInputBuf[sizeof(modalInputBuf) - 1] = '\0';
            }
        }
        if(!fileError.empty())ImGui::TextWrapped("%s",fileError.c_str());
        if(ImGui::Button("Copy into project")){
            std::string path;
            if(project.importAsset(modalInputBuf,ProjectManager::AssetKind::Model,path,fileError)){
                pushUndo(world);
                auto* o=world.createObject(fs::u8path(path).stem().u8string(),ObjectShape::CustomModel);
                o->mesh.modelPath=path;
                o->mesh.albedo=glm::vec3(1);
                world.rebuildPhysicsBody(*o);
                choose(o->id);
                lua.appendLog("[Project] Imported model: "+path);
                ImGui::CloseCurrentPopup();
            }
        }
        ImGui::SameLine();
        if (ImGui::Button("Cancel")) ImGui::CloseCurrentPopup();
        ImGui::EndPopup();
    }
}

} // namespace Flux

namespace Flux {
// Driven only by --capture ... --panel TestPlay. Exercise the actual immediate-mode
// controls. The test sends no OS input and never writes scene or layout files.
void EditorUI::testPlayback(World& world,bool playing){
    auto& io=ImGui::GetIO();
    io.ConfigInputTrickleEventQueue=false;
    const auto ticks=world.physicsStats().ticks;
    auto frame=(testFrame++%42)+1;
    static int actor=0;
    static size_t initialObjects=0;
    static glm::vec3 origin;
    if(frame==7){initialObjects=world.getObjects().size();actor=0;}
    if(frame==11){
        if(auto* walker=world.findByName("Preview controller")){
            actor=walker->id;origin=world.getWorldPosition(actor);
            io.AddKeyEvent(ImGuiKey_W,true);
        }
    }
    if(frame==17)io.AddKeyEvent(ImGuiKey_W,false);
    auto check=[&](bool ok,const char* text){
        std::cout<<(ok?"[OK] ":"[FAIL] ")<<text<<"  (tick "<<ticks<<")"<<std::endl;
        if(!ok)throw std::runtime_error(text);
    };
    auto click=[&](int start,int button){
        auto pos=playbackButtons[button];
        if(frame<start || frame>start+2)return;
        io.AddMousePosEvent(pos.x,pos.y);
        if(frame==start+1)io.AddMouseButtonEvent(0,true);
        if(frame==start+2)io.AddMouseButtonEvent(0,false);
    };
    click(8,0);
    if(frame==14)check(playing && ticks>0,"Play button advances simulation");
    click(16,1);
    if(frame==19){
        check(playing && paused,"Pause button");pausedTick=ticks;
        if(actor){
            auto d=world.getWorldPosition(actor)-origin;
            std::cout<<"[Physics] W displacement "<<d.x<<", "<<d.y<<", "<<d.z<<std::endl;
            check(d.x*d.x+d.z*d.z>.001f,"W moves preview controller");
            auto* view=world.findByName("Preview camera");
            check(view && view->parentId==actor && view->camera.enabled && view->camera.isMainCamera,"walk camera follows player");
        }
    }
    if(frame==22)check(ticks==pausedTick,"paused world holds");
    click(23,2);
    if(frame==28)check(paused && ticks==pausedTick+1,"step advances one physics tick");
    click(29,1);
    if(frame==34)check(playing && !paused && ticks>pausedTick+1,"resume simulation");
    click(35,0);
    if(frame==39){
        check(!playing && !ticks,"Stop button returns to edit mode");
        check(world.getObjects().size()==initialObjects && (!actor || !world.findById(actor)),"Stop restores scene contents");
    }
}
} // namespace Flux

namespace Flux {
// Like TestPlay, inject events in the hidden ImGui context only. Positions are
// relative to the dock, so the checks cover both compact and full layouts.
void EditorUI::testControls(RenderSystem& renderer){
    auto& io=ImGui::GetIO();
    io.ConfigInputTrickleEventQueue=false;
    const int frame=++testFrame;
    auto check=[](bool ok,const char* name){
        std::cout<<(ok?"[OK] ":"[FAIL] ")<<name<<std::endl;
        if(!ok)throw std::runtime_error(name);
    };
    auto search=[&](int start,const char* text){
        if(frame==start || frame==start+1){
            io.AddKeyEvent(ImGuiMod_Ctrl,frame==start);
            io.AddKeyEvent(ImGuiKey_K,frame==start);
        }
        if(frame==start+4)io.AddInputCharactersUTF8(text);
        if(frame==start+6 || frame==start+7)io.AddKeyEvent(ImGuiKey_Enter,frame==start+6);
    };
    search(9,"exposure");
    if(frame==18)check(deck.tab==1 && filtered.size()==1 && actions[filtered[0]].control=="exposure","Ctrl+K filters settings");
    auto* inspector=ImGui::FindWindowByName("Inspector");
    if(!inspector || frame<19)return;
    const auto p=inspector->InnerRect.Min;
    auto click=[&](int start,float x,float y){
        if(frame<start || frame>start+2)return;
        io.AddMousePosEvent(x,y);
        if(frame>start)io.AddMouseButtonEvent(0,frame==start+1);
    };
    click(20,p.x+30,p.y+147);
    if(frame==24)check(deck.pins.count("exposure")!=0,"Pin exposure");
    click(26,inspector->InnerRect.Max.x-36,p.y+32);
    if(frame==30)check(deck.tab==6,"Pinned tab");
    search(32,"hud performance");
    if(frame==41)check(deck.tab==4,"Jump to Debug");
    click(43,inspector->InnerRect.Max.x-48,p.y+147);
    if(frame==47)check(!hud.stats,"HUD switch");
    search(49,"bindmove");
    if(frame==58)check(deck.tab==5,"Jump to binding");
    if(frame==60)deck.listening=0;
    if(frame==61 || frame==62)io.AddKeyEvent(ImGuiKey_J,frame==61);
    if(frame==63)check(deck.keys[0]=='J' && deck.listening<0,"Bind Move to J");
    if(frame==64 || frame==65)io.AddKeyEvent(ImGuiKey_E,frame==64);
    if(frame==66)check(gizmoMode==GizmoMode::Rotate,"Rotate shortcut");
    if(frame==67 || frame==68)io.AddKeyEvent(ImGuiKey_J,frame==67);
    if(frame==69)check(gizmoMode==GizmoMode::Move,"Rebound shortcut");
    search(71,"copper transform position");
    if(frame==81)check(deck.tab==0 && getSelectedObjectId()!=0 && jumpField=="Position","Object parameter search");
    if(frame==83){
        Studio::Telemetry copy;copy.load(hud.save());
        check(copy.save()==hud.save() && !deck.catalog(renderer.getEnvironment()!=nullptr,nullptr).empty(),"HUD layout round trip");
    }
}
} // namespace Flux
