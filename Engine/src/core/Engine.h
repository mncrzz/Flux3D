#pragma once

#include "scene/World.h"
#include "audio/AudioEngine.h"
#include "core/FrameCapture.h"
#include "renderer/RenderSettings.h"
#include <memory>

struct GLFWwindow;
class Camera;

namespace Flux {

class RenderSystem;
class LuaEngine;
class EditorHost;
class ProjectManager;
class GameUISystem;

class Engine {
public:
    explicit Engine(std::unique_ptr<EditorHost>);
    ~Engine();

    bool initialize(int width = 1440, int height = 840, const LaunchOptions& args = {});
    bool failed() const { return capture.failed; }
    void run();
    void shutdown();

private:
    LaunchOptions options;
    FrameCapture capture;
    std::unique_ptr<Camera> prePlayCamera;
    GLFWwindow* window = nullptr;
    unsigned int captureFBO = 0, captureColor = 0;
    int scrWidth = 1440;
    int scrHeight = 840;

    bool standaloneMode = false;
    bool shutdownDone = false;
    bool cameraMode = false;
    bool showUI = true;
    bool isPlaying = false;
    bool firstMouse = true;
    float lastX = 720.0f;
    float lastY = 420.0f;
    float scrollDelta = 0.0f;
    bool prevUiMouseDown = false;
    bool smoothCamInit = false;
    glm::vec3 smoothCamPos = glm::vec3(0.0f);
    glm::vec3 editorFlyVelocity{0};
    RenderSettings prePlaySettings;
    glm::vec3 smoothCamFront = glm::vec3(0.0f, 0.0f, -1.0f);

    WorldSnapshot prePlaySnapshot;
    std::string prePlayScene;
    double sceneSeconds=0,prePlaySeconds=0;
    int previewWalker=0;
    bool pausedCursor=false;
    void startView();
    void captureCursor(bool);

    std::unique_ptr<Camera> camera;
    std::unique_ptr<World> world;
    std::unique_ptr<AudioEngine> audio;
    std::unique_ptr<RenderSystem> renderer;
    std::unique_ptr<LuaEngine> lua;
    std::unique_ptr<ProjectManager> project;
    std::unique_ptr<EditorHost> editor;
    std::unique_ptr<GameUISystem> gameUI;

    void processInput(float dt);
    void verifyProject();
    void restoreEditorSession();
};

} // namespace Flux
