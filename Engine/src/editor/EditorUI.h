#pragma once

#include "project/ProjectManager.h"
#include "scene/World.h"
#include "editor/History.h"
#include "editor/GlassLayer.h"
#include "editor/ControlDeck.h"
#include "editor/Telemetry.h"
#include "editor/CodeEditor.h"
#include "editor/GraphEditor.h"
#include "core/EditorHost.h"
#include "renderer/FrameMetrics.h"
#include <array>
#include <future>
#include <atomic>
#include <glm/glm.hpp>
#include <string>
#include <vector>
#include <unordered_set>

struct GLFWwindow;
struct ImFont;
class Camera;

namespace Flux {

class RenderSystem;
class LuaEngine;
class Shader;
class AudioEngine;

enum class HierarchySelection {
    StarLight,
    FogZone,
    Atmosphere,
    SceneObject
};

class EditorUI final : public EditorHost {
public:
    static bool createTemplate(const std::string& name,int preset);
    bool initialize(GLFWwindow* window);
    bool chooseProject(GLFWwindow*,const LaunchOptions&,FrameCapture&,unsigned,ProjectManager&,World&,RenderSettings&) override;
    static std::string browseProject();
    void shutdown();

    void render(World& world, RenderSystem& renderer, LuaEngine& lua, ProjectManager& project,
                Camera& camera, int winWidth, int winHeight, bool& showUI, bool& isPlaying);
    void setStatusMessage(const std::string& msg, bool isError = false);

    glm::ivec2 getViewportSize() const { return viewportSize; }
    glm::vec2 getViewportImageMin() const { return viewportImageMin; }
    bool isViewportHovered() const { return viewportHovered; }
    bool isWantTextInput() const { return wantTextInput; }
    bool verifyEditing(World&,RenderSystem&,LuaEngine&);
    void previewPanel(const std::string& name,int id)override;
    bool freezeSimulation()const override{return paused && !stepOnce;}
    bool advanceTick()const override{return paused && stepOnce;}
    glm::vec3 movementInput()const override;
    void finishFrame() {stepOnce=false;}
    bool mayClose()override;
    bool closeRequested()const override{return readyToClose;}
    void loadLayout();
    void saveLayout(const std::string& activeProjectDir = "") const;
    const std::string& getSavedProjectDir() const { return savedProjectDir; }
    int getSelectedObjectId() const {
        return (selectionType == HierarchySelection::SceneObject) ? selectedObjectId : 0;
    }
    GizmoMode getGizmoMode() const { return gizmoMode; }
    int getDraggingAxis() const { return draggingAxis; }
    void setAudioEngine(AudioEngine* a) { audioEngine = a; }

private:
    AudioEngine* audioEngine = nullptr;
    bool initialized = false;
    bool wantTextInput = false;
    HierarchySelection selectionType = HierarchySelection::Atmosphere;
    GizmoMode gizmoMode = GizmoMode::Move;
    int selectedObjectId = 0;
    std::string shownEnvironment,codeProject,scriptError;
    CodeEditor scriptEditor,shaderEditor{true};
    GraphEditor graphEditor;
    void graphField(SceneObject&,ProjectManager&,RenderSystem&);
    RaycastHit pickVisible(const World&,RenderSystem&,glm::vec3,glm::vec3,bool icons=false)const;
    void applySurface(SceneObject&,const std::string&,bool record=true);
    void surfacePicker(SceneObject&,RenderSystem&);
    int scriptTemplate=0,attachScriptId=0;
    int draggingAxis = -1;

    glm::ivec2 viewportSize = glm::ivec2(800, 500);
    glm::vec2 viewportImageMin = glm::vec2(0.0f, 0.0f);
    bool viewportHovered = false;

    // Dock nodes persist in a separate settings file so legacy layouts
    // and the user's window positions survive an editor upgrade.
    float hierarchyW = 270.0f;
    float inspectorW = 350.0f;
    float bottomH = 260.0f;
    float uiScale = 1.0f;
    std::string savedProjectDir;
    bool consoleErrorsOnly = false;
    std::string lastBuildDir;
    std::string lastBuildStatus;
    struct BuildReport{std::string exe,log;bool ok=false;};
    std::future<BuildReport> publishTask;
    std::shared_ptr<std::atomic<float>> progress;
    bool revealBuild=false;

    ImFont* uiFont = nullptr;
    ImFont* strong = nullptr;
    ImFont* brandFont = nullptr;
    ImFont* codeFont = nullptr;

    char hierarchySearch[128] = {};
    std::unordered_map<int,std::vector<int>> childrenByParent;
    std::unordered_set<int> filterMatches;
    int revealObject=0;
    glm::vec3 grabOrigin{0}, grabOffset{0};
    void choose(int id);
    void placePiece(World&, RenderSystem&, int key, glm::vec3 start, glm::vec3 dir, bool drop);
    void renderPalette(World&, RenderSystem&, Camera&);
    int renamingObjectId = 0;
    char renameBuf[128] = {};
    bool focusRenameInput = false;

    History history;
    bool snap=false, maxScene=false,resetDock=false,paused=false,stepOnce=false;
    bool layoutNarrow=false, pendingFocus=false, showCommands=false;
    Studio::GlassLayer glass;
    Studio::ControlDeck deck;
    Studio::Telemetry hud;
    glm::vec4 paletteBounds{};
    float menuHeight=44,tabMix=1;
    int lastTab=-1,inspected=0;
    void inspectorTabs();
    void sceneProperties(World&,RenderSystem&,LuaEngine&,ProjectManager&);
    void hierarchyHeading(ProjectManager&);
    void toolPalette(World&,Camera&,bool);
    void hudMenu();
    float snapMove=.25f,snapRotate=15.f,snapScale=.1f,dragDistance=0.f;
    glm::vec3 dragStart{0},focusTarget{};
    std::optional<History::Properties> dragEdit;
    unsigned dockAssets=0,sceneDock=0,commandIndex=0;
    std::string sceneKey,activeNotice;
    float noticeTime=0;
    struct Action {
        std::string title,hint,filter,control,section,field;
        int kind=0,id=0;
    };
    std::vector<Action> actions;
    std::vector<size_t> filtered;
    std::string jumpGroup,jumpField;
    float jumpFlash=0;
    char commandSearch[128]{};
    int focusedAsset=0;
    bool allParts=false;
    std::vector<int> matchingParts,placedParts,missingParts;
    std::string preview;
    int previewObject=0,previewFrames=0;
    std::array<glm::vec2,3> playbackButtons{};
    glm::vec2 testSwatch{};
    std::string testMaterial;
    int testCube=0;
    int testFrame=0;
    uint64_t pausedTick=0;
    void testPlayback(World&,bool);
    void testControls(RenderSystem&);
    std::array<float,240> frameTimes{},gpuTimes{};
    int sampleIndex=0,validSamples=0;
    uint64_t measured=0;
    FrameMetrics::Sample profileSample;
    bool profileHold=false,pickFocus=false,dragSplit=false;
    void renderEnvironmentInspector(World&,RenderSystem&);
    void gradeControls(World&,RenderSystem&);
    float modelSize=108;
    unsigned pendingLayout=0,workspaceMode=0;
    void workspace(World&,RenderSystem&,LuaEngine&,ProjectManager&,Camera&,int,int,bool&);
    void menuBrand();
    void menuWindows(RenderSystem&,ProjectManager&);
    void viewportTools(RenderSystem&,Camera&,bool);
    void viewportOverlay(World&,Camera&,RenderSystem&,bool);
    void commands(World&,RenderSystem&,LuaEngine&,ProjectManager&,Camera&,bool&);
    void frameObject(World&,Camera&,int);
    void notice(const std::string&);
    void panelsEnvironment(World&,RenderSystem&,Camera&);
    void drawPerformance(RenderSystem&,const World&);
    void renderTransform(World&,SceneObject&);
    void folderIcon(const SceneObject&,int);
    void saveProject(World&,RenderSystem&,ProjectManager&,LuaEngine&);
    void buildDialog(ProjectManager&);
    enum class Intent { None, NewProject, OpenProject, NewScene, Example, SaveAs, Reload, OpenScene, Exit };
    Intent pendingScene=Intent::None;
    std::string requestedFile,fileError;
    bool askUnsaved=false,readyToClose=false,scenePrompt=false;
    bool sceneViewPending=false;
    char savedViewName[100]{};
    int startingTemplate=0;
    void requestScene(Intent,const std::string& path={});
    void sceneDialogs(World&,RenderSystem&,ProjectManager&,LuaEngine&);
    void adoptScene(World&,RenderSystem&,ProjectManager&,LuaEngine&);

    bool openNewScriptModal = false;
    bool openBuildModal = false;
    bool openImportModelModal = false;
    bool openSavePrefabModal = false;
    char prefabNameBuf[128] = "MyPrefab";
    int prefabTargetObjId = 0;
    char modalInputBuf[256] = {};
    int projectSubFolder = 6;
    int helpPage=0;
    bool showHelp=false;
    void helpDialog();

    bool assetViewGrid = true;
    float assetThumbnailSize = 76.0f;
    char assetSearchFilter[128] = {};
    ProjectManager* currentProject = nullptr;

    BuildSettings buildSettings;
    char buildTitleBuf[256] = "";
    char buildVersionBuf[32] = "";
    char buildAuthorBuf[64] = "";
    char buildIconBuf[256] = "";

    void applyStudioTheme();
    void pushUndo(const World& world);
    void performUndo(World& world,RenderSystem&, LuaEngine& lua,bool redo=false);
    void processEditorHotkeys(World& world, ProjectManager& project, RenderSystem& renderer, LuaEngine& lua, Camera& camera, bool isPlaying);

    void openScriptInEditor(const std::string& fileName, ProjectManager& project, LuaEngine& lua);
    void renderTexturePicker(const char* label, std::string& pathOut, ProjectManager& project);

    void renderMenuBar(World& world, RenderSystem& renderer, LuaEngine& lua, ProjectManager& project, Camera& camera,bool& play);
    void renderToolbar(World& world, ProjectManager& project, RenderSystem& renderer, LuaEngine& lua, Camera& camera, int winWidth, float topY, bool& isPlaying);
    void renderHierarchy(World& world, ProjectManager& project, LuaEngine& lua, Camera& camera,
                         RenderSystem& renderer, float topY, float leftH);
    void renderHierarchyNode(World& world, ProjectManager& project, LuaEngine& lua, Camera& camera, int objId);
    void renderSceneViewport(World& world, RenderSystem& renderer, Camera& camera, float x, float y, float w, float h, bool isPlaying);
    void renderInspector(World& world, RenderSystem& renderer, LuaEngine& lua, ProjectManager& project, Camera& camera);
    void renderBottomDock(RenderSystem& renderer, LuaEngine& lua, ProjectManager& project, World& world, Camera&, float x, float y, float w, float h);

    void renderProjectTab(ProjectManager& project, World& world, RenderSystem& renderer, LuaEngine& lua);
    void renderDocsTab();

    void renderModals(ProjectManager& project, World& world, RenderSystem& renderer, LuaEngine& lua);
};

} // namespace Flux
