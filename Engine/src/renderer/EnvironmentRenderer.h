#pragma once

#include "renderer/EnvironmentFormat.h"
#include "renderer/Shader.h"
#include "renderer/ViewRig.h"
#include "scene/PieceLibrary.h"
#include <array>
#include <filesystem>
#include <functional>
#include <memory>
#include <unordered_map>
#include <vector>

class Camera;
namespace Flux {
struct RenderSettings;
class RenderSystem;

// Shared PBR vertex streams and optional per-object scene library.
class EnvironmentRenderer {
public:
    explicit EnvironmentRenderer(RenderSystem* engine):owner(engine){}
    ViewRig* viewRig(){return rig.get();}
    Shader& graphTemplate(){return surface;}
    struct Swatch {
        std::string name;
        unsigned int thumbnail = 0, size = 0;
    };
    const std::vector<Swatch>& swatches() const { return previews; }
    const Environment::Header& stats() const { return header; }
    ~EnvironmentRenderer();
    bool load(const std::string& path, unsigned int quad, bool editable,
              const std::function<void(float)>& progress, int textureLimit);
    const PieceLibrary& library() const { return *pieces; }
    std::shared_ptr<const PieceLibrary> collisionLibrary() const {return pieces;}
    void prepareCatalog();
    unsigned int icon(int key) const {
        auto it=icons.find(key);
        return it==icons.end()?0:it->second;
    }
    void sync(const World&);
    void bindReceiver(Shader& program,bool torch) const;
    void bindProbe(Shader& program,const glm::vec3& origin) const;
    const glm::mat4& sunlightMatrix()const{return sunVP;}
    void drawSelection(int part) const;
    bool verifyShadowMotion(World& scratch);
    const std::array<unsigned,3>* materialMaps(const std::string& name)const{
        auto it=textures.find(name);
        return it==textures.end()?nullptr:&it->second;
    }
    bool reload(std::string& error);
    std::vector<Shader*> shaders();
    void draw(const RenderSettings&, const Camera&, glm::mat4& projection, const glm::mat4& view, int width,
              int height, unsigned int hdr, float time);
    void finish(const RenderSettings&, unsigned int color, unsigned int depth, unsigned int target);
    void invalidateHistory() { historyValid = false; }

private:
    RenderSystem* owner;
    std::shared_ptr<PieceLibrary> pieces=std::make_shared<PieceLibrary>();
    float refreshAfter = -1;
    bool shadowsDirty = false;
    std::array<glm::vec4,8> liveLights{}, liveColors{}, liveDirections{};
    int lightCount = 0;
    using Id = unsigned int;
    using Maps = std::array<Id, 3>;
    struct Target {
        Id fbo = 0, color = 0, depth = 0;
        int w = 0, h = 0;
        void init(int width, int height, bool withDepth = false, bool depthOnly = false);
        void begin() const;
        void release();
    };
    Environment::Header header{};
    glm::vec3 liveSun{};
    int diagnostic=0;
    std::vector<Environment::Material> materials;
    std::vector<Environment::Group> groups;
    std::vector<Environment::Light> lamps;
    std::unordered_map<std::string, Maps> textures;
    std::array<Maps,4> clothMaps{};
    std::unique_ptr<ViewRig> rig;
    Target handMap;
    Id rigMotion=0;
    glm::mat4 handLight{1};
    void drawRig(const RenderSettings& settings);
    int materialLimit=16384;
    std::unordered_map<int, Id> icons;
    bool catalogReady = false;
    std::vector<Swatch> previews;
    std::vector<Maps> bindings;
    std::filesystem::path root;
    Shader surface, sky, depthShader, dust, air, resolve, downsample, exposure, lens;
    Id vao = 0, vbo = 0, ebo = 0, quad = 0;
    Id gi = 0, moment = 0, panorama = 0, signs = 0, pointSampler = 0;
    std::array<Id, 6> probes{};
    Target sunMap, spotMap, mirror, volume;
    std::array<Target, 2> histories, meters;
    std::array<Target, 5> bloom;
    glm::mat4 sunVP{1}, spotVP{1}, mirrorVP{1}, vp{1}, stableVP{1}, previousVP{1};
    glm::vec3 eye{}, torchPosition{}, torchDirection{};
    float skyRotation = 0, skyGain = 1, time = 0, lastTime = 0;
    int width = 0, height = 0, frame = 0;
    bool historyValid = false, bakeDirty = true, probeSun = true, probeBaked = true;
    void loadSky();
    void resize(int w, int h);
    void shadow(const Target&, const glm::mat4&);
    void geometry(const glm::mat4& matrix, const glm::vec3& origin, int pass, const RenderSettings&);
    void generateProbes(const RenderSettings&);
    void drawDust();
    void fullscreen() const;
};
} // namespace Flux
