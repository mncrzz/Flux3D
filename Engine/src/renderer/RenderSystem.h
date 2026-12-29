#pragma once

#include "renderer/Shader.h"
#include "renderer/MaterialGraph.h"
#include "renderer/RenderSettings.h"
#include "renderer/FrameMetrics.h"
#include <glm/glm.hpp>
#include <memory>
#include <functional>
#include <string>
#include <unordered_map>
#include <vector>

class Camera;

namespace Flux {

class World;
class GameUISystem;
class EnvironmentRenderer;
class AssetImports;
struct CameraComponent;
struct SoftRenderVert;
enum class ObjectShape;

struct SoftMeshGPU {
    unsigned int VAO = 0;
    unsigned int VBO = 0;
    size_t vertCapacity = 0;
    unsigned int vertCount = 0;
};

struct MeshBuffer {
    unsigned int VAO = 0;
    unsigned int VBO = 0;
    unsigned int EBO = 0;
    unsigned int indexCount = 0;
    unsigned int diffuseTex = 0;
    glm::vec3 tint{1.0f};
};

struct ModelMeshData {
    glm::vec3 lower{1.e30f},upper{-1.e30f};
    std::vector<glm::vec3> positions;
    std::vector<unsigned int> indices;
};

struct ModelAsset {
    std::vector<MeshBuffer> meshes;
    std::vector<ModelMeshData> rawMeshes;
    bool failed = false;
};

class RenderSystem {
public:
    RenderSystem();
    ~RenderSystem();

    bool initialize(int width, int height);
    void shutdown();
    void resize(int width, int height);

    void render(const World& world, Camera& camera, float time, int width, int height,
                bool toViewportTexture = false, int selectedObjectId = 0,
                int gizmoMode = 0, int activeGizmoAxis = -1, bool showGrid = false,
                bool showEditorIcons = false, const CameraComponent* activeCamComp = nullptr,
                GameUISystem* uiSys = nullptr, unsigned int outputFBO = 0);

    RenderSettings& getSettings() { return settings; }
    const FrameMetrics::Sample& statistics() const { return metrics.last(); }
    const auto& histogram(bool update) {
        if(update && viewportFBO && fbWidth>0 && fbHeight>0)metrics.sample(viewportFBO,fbWidth,fbHeight);
        return metrics.rgb;
    }
    const EnvironmentRenderer* getEnvironment() const { return environment.get(); }
    EnvironmentRenderer* getEnvironment() { return environment.get(); }
    void syncEnvironment(World&);
    void bindCollisions(World&);
    unsigned int getViewportTexture() const { return viewportColorTex; }
    std::vector<Shader*> getEditableShaders();
    bool reloadAllShaders(std::string* outError = nullptr);
    bool prepareEnvironment(const std::function<void(float)>& progress={}, int textureLimit=16384);
    void resetHistory();
    bool previewGraph(const MaterialGraph& graph,std::string& error);
    unsigned int renderMaterialPreview(float time,float rotation,bool cube=false);
    void setLiveMaterial(const std::string& name){liveMaterial=name;}
    void invalidateMaterial(const std::string& name){materials.erase(name);materialIcons[name].dirty=true;}
    unsigned materialThumbnail(const std::string& name);
    bool verifyMaterials(std::string& error);

    bool loadCustomSkybox(const std::string& folderPath);
    unsigned int getOrLoadTexture2D(const std::string& path,bool wait=true);
    const ModelAsset* getOrLoadModel(const std::string& path,bool wait=true);
    static std::vector<std::string> modelFiles(const std::string& path);
    size_t pendingAssets()const;
    void pumpImports();

    unsigned int getOrRenderModelThumbnail(const std::string& path);
    unsigned int getOrRenderShapeThumbnail(ObjectShape shape);
    unsigned int getOrRenderPrefabThumbnail(const std::string& prefabPath, World& tempWorld);

private:
    friend class EnvironmentRenderer;
    struct Caster{
        int id;
        ObjectShape shape;
        glm::mat4 transform;
        const ModelAsset* asset;
        bool deforming;
    };
    std::vector<Caster> sceneCasters;
    bool castersChanged=true;
    void updateCasters(const World&,bool wait);
    void drawCasters(const glm::mat4&);
    struct MaterialProgram {
        std::unique_ptr<Shader> shader,environmentShader;
        MaterialGraph::Code code;
        unsigned base=0,environmentBase=0;
        bool attempted=false;
    };
    MaterialProgram graphPreview;
    struct MaterialIcon{unsigned texture=0;bool dirty=true;};
    std::unordered_map<std::string,MaterialIcon> materialIcons;
    unsigned renderPreview(MaterialProgram&,float,float,bool,MaterialIcon*);
    std::unordered_map<std::string,MaterialProgram> materials;
    std::string liveMaterial;
    unsigned int previewTexture=0,previewFBO=0,previewDepth=0;
    void clearMaterials();
    bool buildMaterial(MaterialProgram&,MaterialGraph::Code,std::string& error);
    MaterialProgram* materialFor(const std::string& name);
    void bindMaterial(MaterialProgram&,bool wait,bool onLibrary=false);
    FrameMetrics metrics;
    std::shared_ptr<AssetImports> imports;
    float skyLod=0;
    RenderSettings settings;
    std::unique_ptr<EnvironmentRenderer> environment;
    std::string activeEnvironment;

    std::unique_ptr<Shader> depthShader;
    std::unique_ptr<Shader> skyShader;
    std::unique_ptr<Shader> surfaceShader;
    std::unique_ptr<Shader> starShader;
    std::unique_ptr<Shader> volumetricShader;
    std::unique_ptr<Shader> compositeShader;
    std::unique_ptr<Shader> gizmoShader;
    std::unique_ptr<Shader> workplaneShader,selectionShader;
    std::unique_ptr<Shader> particleShader;
    std::unique_ptr<Shader> jellyShader;

    unsigned int cubeVAO = 0, cubeVBO = 0;
    unsigned int sphereVAO = 0, sphereVBO = 0, sphereEBO = 0;
    unsigned int sphereIndexCount = 0;
    unsigned int planeVAO = 0, planeVBO = 0;
    unsigned int cylVAO = 0, cylVBO = 0, cylEBO = 0;
    unsigned int cylIndexCount = 0;
    unsigned int skyboxVAO = 0, skyboxVBO = 0;
    unsigned int quadVAO = 0, quadVBO = 0;

    unsigned int selectionFBO = 0, selectionTexture = 0;

    unsigned int gizmoMoveVAO = 0, gizmoMoveVBO = 0;
    unsigned int gizmoRotateVAO = 0, gizmoRotateVBO = 0;
    unsigned int gizmoRotateVertexCount = 0;
    unsigned int gizmoScaleVAO = 0, gizmoScaleVBO = 0;
    unsigned int gizmoScaleVertexCount = 0;
    unsigned int gizmoCamVAO = 0, gizmoCamVBO = 0;
    unsigned int gizmoCamVertexCount = 0;
    unsigned int gizmoLightVAO = 0, gizmoLightVBO = 0;
    unsigned int gizmoLightVertexCount = 0;
    unsigned int wireBoxVAO = 0, wireBoxVBO = 0;

    unsigned int depthFBO = 0, depthMap = 0;
    unsigned int hdrFBO = 0, hdrColorTex = 0, hdrDepthTex = 0;
    unsigned int volFBO = 0, volColorTex = 0;
    unsigned int viewportFBO = 0, viewportColorTex = 0;
    unsigned int customSkyboxTex = 0;
    std::string loadedSkyboxFolder;

    std::unordered_map<std::string, unsigned int> textureCache;
    std::unordered_map<std::string, ModelAsset> modelCache;
    std::unordered_map<int, SoftMeshGPU> softMeshCache;
    std::unordered_map<std::string, unsigned int> thumbnailCache;
    std::unordered_map<int, unsigned int> shapeThumbnailCache;

    unsigned int thumbFBO = 0;
    unsigned int thumbDepthRB = 0;
    void initThumbnailFBO();
    void destroyThumbnailFBO();
    void renderDecals(const World& world, const glm::mat4& view, const glm::mat4& projection);
    void drawPrimitive(ObjectShape shape) const;

    void syncSoftMeshes(const World& world);
    void drawSoftMesh(int objId) const;

    int fbWidth = 0;
    int fbHeight = 0;

    void createGeometry();
    void destroyGeometry();
    void createShadowMap();
    void createFramebuffers(int width, int height);
    void destroyFramebuffers();
};

} // namespace Flux
