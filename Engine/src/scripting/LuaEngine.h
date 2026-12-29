#pragma once

#include <glm/vec3.hpp>
#include <string>
#include <vector>
#include <unordered_map>

struct lua_State;
struct GLFWwindow;
class Camera;

namespace Flux {

class World;
class AudioEngine;
class RenderSystem;
class GameUISystem;
struct CollisionEvent;
struct SceneObject;

class LuaEngine {
public:
    LuaEngine() = default;
    ~LuaEngine();

    bool initialize(World* world, Camera* camera, GLFWwindow* window = nullptr);
    void shutdown();

    bool runScript(const std::string& code, std::string* outError = nullptr);
    void callUpdate(float dt);

    void updateObjectScripts(World& world, const std::string& scriptsDir, float dt);
    void dispatchCollisions(World& world, const std::vector<CollisionEvent>& collisions);
    void dispatchUIClicks(const std::vector<int>& clickedIds);
    void resetObjectScripts();
    void reloadScript(const std::string& path);
    bool checkScript(const std::string& code,const std::string& name,std::string& message,int& line);
    std::vector<std::string> symbols(const std::string& module);

    bool isUpdateActive() const { return updateActive; }
    void setUpdateActive(bool active) { updateActive = active; }

    const std::vector<std::string>& getLog() const { return logLines; }
    void clearLog() { logLines.clear(); }
    void appendLog(const std::string& msg);

    void setAudioEngine(AudioEngine* a) { audioRef = a; }
    void setRenderSystem(RenderSystem* r) { renderRef = r; }
    void setGameUISystem(GameUISystem* ui) { uiRef = ui; }
    void setViewRay(glm::vec3 origin,glm::vec3 direction){viewOrigin=origin;viewDirection=direction;}
    void setTrace(bool enable){trace=enable;}
    bool checkComponents(const std::vector<SceneObject>&,const std::string& scriptsDir,
                         std::string& error,std::string& file,int& line);
    void setMouseDelta(float dx, float dy) { mouseDeltaX = dx; mouseDeltaY = dy; }
    void setCurrentCursorLocked(bool locked) { currentCursorLocked = locked; }
    int consumePendingCursorLock() {
        int out = pendingCursorLock;
        pendingCursorLock = -1;
        return out;
    }

    std::string consumePendingSceneLoad() {
        std::string out = pendingSceneLoad;
        pendingSceneLoad.clear();
        return out;
    }

private:
    lua_State* L = nullptr;
    World* worldRef = nullptr;
    Camera* cameraRef = nullptr;
    AudioEngine* audioRef = nullptr;
    RenderSystem* renderRef = nullptr;
    GameUISystem* uiRef = nullptr;
    GLFWwindow* windowRef = nullptr;
    float mouseDeltaX = 0.0f;
    float mouseDeltaY = 0.0f;
    bool currentCursorLocked = false;
    int pendingCursorLock = -1;
    bool trace=false;
    bool updateActive = false;
    std::vector<std::string> logLines;
    std::string pendingSceneLoad;
    std::vector<int> pendingDestroyIds;
    std::unordered_map<int, int> uiClickCallbacks;

    struct ObjectScriptState {
        int envRef = -1;
        std::string loadedPath;
        bool failed = false;
    };
    std::unordered_map<int, ObjectScriptState> objectScripts;

    glm::vec3 viewOrigin{},viewDirection{0,0,-1};
    std::string assetPath(const char* path)const;
    void registerBindings();
    void pushSelfTable(int objectId, const std::string& name);
    static LuaEngine* getInstance(lua_State* state);
};

} // namespace Flux
