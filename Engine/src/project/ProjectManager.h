#pragma once

#include <glm/glm.hpp>
#include <string>
#include <vector>
#include <functional>

class Camera;
namespace Flux {

class World;
struct SceneObject;
struct RenderSettings;
struct WorldSnapshot;

struct BuildSettings {
    std::string gameTitle = "New project";
    std::string version = "1.0.0";
    std::string author;
    std::string startupScene = "Main.fluxscene";
    std::string iconPath = "textures/icon.ico"; // .ico or .png/.jpg
    int width = 1280;
    int height = 720;
    bool fullscreen = false;
    bool makeZip = true;
};

struct ProjectInfo {
    std::string name;
    std::string rootDir;
    std::string activeScene = "Main.fluxscene";
};

struct SceneView {
    std::string name;
    glm::vec3 eye{};
    float yaw=-90.f,pitch=0.f,fov=55.f;
    void apply(Camera& camera) const;
};

class ProjectManager {
public:
    static constexpr const char* workspace = "../Projects";
    bool createProject(const std::string& name, const std::string& baseDir = workspace);
    bool openProject(const std::string& projectDir);
    bool ensureDefaultProject();
    std::vector<SceneView> sceneViews()const;
    bool saveViews(const std::vector<SceneView>&)const;
    void initialView(Camera&,const RenderSettings&)const;
    void setRootDir(const std::string& dir) { current.rootDir = dir; }
    static std::vector<std::string> listProjects(const std::string& baseDir = workspace);

    bool saveScene(const std::string& sceneName, const World& world, const RenderSettings& settings);
    bool loadScene(const std::string& sceneName, World& world, RenderSettings& settings);

    bool savePrefab(const std::string& prefabName, int rootObjectId, const World& world);
    SceneObject* instantiatePrefab(const std::string& prefabPath, World& world, const glm::vec3& spawnPos = glm::vec3(0.0f));

    enum class AssetKind { Model, Texture, Audio };
    bool importAsset(const std::string& source,AssetKind kind,std::string& destination,std::string& error)const;
    bool createNewScript(const std::string& fileName, const std::string& content = "");
    static bool saveText(const std::string& path,const std::string& text,bool allowReplace=true);
    std::vector<std::string> listAssets(const std::string& subDir) const;

    BuildSettings loadBuildSettings() const;
    bool saveBuildSettings(const BuildSettings& settings) const;
    bool buildProject(const World& world, const RenderSettings& settings, const BuildSettings& buildCfg,
                      std::string& outBuildExePath, std::string& outLog);
    bool publish(const BuildSettings& buildCfg,std::string& exe,std::string& message,
                 const std::function<void(float)>& progress={})const;

    const ProjectInfo& getProject() const { return current; }
    void restoreActiveScene(const std::string& scene){current.activeScene=scene;}
    std::string getScriptsDir() const;
    std::string getShadersDir() const;
    std::string getScenesDir() const;
    std::string getModelsDir() const;
    std::string getTexturesDir() const;
    std::string getPrefabsDir() const;
    std::string getBuildsDir() const;

private:
    bool readScene(const std::string&,WorldSnapshot&,RenderSettings&)const;
    ProjectInfo current;
};

} // namespace Flux
