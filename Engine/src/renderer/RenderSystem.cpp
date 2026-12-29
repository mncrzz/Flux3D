#include "renderer/RenderSystem.h"
#include "renderer/CameraEffects.h"
#include "renderer/EnvironmentRenderer.h"
#include "scene/World.h"
#include "ui/GameUISystem.h"
#include "camera.h"
#include <glad/glad.h>
#include <glm/gtc/matrix_transform.hpp>
#include <assimp/Importer.hpp>
#include <assimp/scene.h>
#include <assimp/postprocess.h>
#include "stb_image.h"
#include <cmath>
#include <cstddef>
#include <filesystem>
#include <fstream>
#include <iostream>

namespace fs = std::filesystem;

namespace Flux {

static constexpr unsigned int SHADOW_SIZE = 2048;

RenderSystem::RenderSystem() = default;

void RenderSystem::bindCollisions(World& world){
    world.setPieceLibrary(environment?environment->collisionLibrary():nullptr);
}
void RenderSystem::syncEnvironment(World& world) {
    bindCollisions(world);
    if(environment) environment->sync(world);
}

bool RenderSystem::prepareEnvironment(const std::function<void(float)>& progress,int textureLimit) {
    bool changedProject=Shader::setProjectRoot(settings.assetRoot);
    if(changedProject){
        clearMaterials();
        environment.reset();activeEnvironment.clear();
        std::string error;
        if(!reloadAllShaders(&error))std::cerr<<"[Shader] "<<error<<std::endl;
        resetHistory();
    }
    const std::string path = settings.environmentFile.empty() ? std::string{} :
        (fs::u8path(settings.assetRoot) / fs::u8path(settings.environmentFile)).u8string();
    const auto key = path.empty()?path:(path + (settings.editableEnvironment?"#editable":"#fixed"));
    if (key == activeEnvironment) return path.empty() || environment != nullptr;
    environment.reset();
    activeEnvironment = key;
    if (path.empty()) return true;
    auto next = std::make_unique<EnvironmentRenderer>(this);
    if (!next->load(path, quadVAO, settings.editableEnvironment,progress,textureLimit)) return false;
    environment = std::move(next);
    return true;
}

void RenderSystem::resetHistory() {
    if (environment) environment->invalidateHistory();
}

RenderSystem::~RenderSystem() {
    shutdown();
}

bool RenderSystem::initialize(int width, int height) {
    depthShader = std::make_unique<Shader>();
    skyShader = std::make_unique<Shader>();
    surfaceShader = std::make_unique<Shader>();
    starShader = std::make_unique<Shader>();
    volumetricShader = std::make_unique<Shader>();
    compositeShader = std::make_unique<Shader>();
    gizmoShader = std::make_unique<Shader>();
    workplaneShader=std::make_unique<Shader>();
    selectionShader=std::make_unique<Shader>();
    particleShader = std::make_unique<Shader>();
    jellyShader = std::make_unique<Shader>();

    std::string err;
    bool ok = true;
    ok &= depthShader->loadFromFiles("depth", "shaders/depth.vert", "shaders/depth.frag", &err);
    ok &= skyShader->loadFromFiles("space_sky", "shaders/space_sky.vert", "shaders/space_sky.frag", &err);
    ok &= surfaceShader->loadFromFiles("space_surface", "shaders/space_surface.vert", "shaders/space_surface.frag", &err);
    ok &= starShader->loadFromFiles("star_emitter", "shaders/star_emitter.vert", "shaders/star_emitter.frag", &err);
    ok &= volumetricShader->loadFromFiles("volumetric", "shaders/fullscreen.vert", "shaders/volumetric.frag", &err);
    ok &= compositeShader->loadFromFiles("composite", "shaders/fullscreen.vert", "shaders/composite.frag", &err);
    ok &= gizmoShader->loadFromFiles("gizmo", "shaders/gizmo.vert", "shaders/gizmo.frag", &err);
    ok &= workplaneShader->loadFromFiles("workplane","shaders/fullscreen.vert","shaders/workplane.frag",&err);
    ok &= selectionShader->loadFromFiles("selection","shaders/selection.vert","shaders/selection.frag",&err);
    ok &= jellyShader->loadFromFiles("jelly", "shaders/jelly.vert", "shaders/jelly.frag", &err);
    bool particleOk = particleShader->loadFromFiles("particle", "shaders/particle.vert", "shaders/particle.frag", &err);
    if (!particleOk) {
        std::cerr << "[SHADER ERROR] particle shader failed: " << err << std::endl;
        ok = false;
    }

    if (!ok) {
        std::cerr << "RenderSystem shader init failed:\n" << err << std::endl;
        return false;
    }

    createGeometry();
    createShadowMap();
    createFramebuffers(width, height);
    if (fs::exists(settings.skyboxFolder)) {
        loadCustomSkybox(settings.skyboxFolder);
    }
    return true;
}

void RenderSystem::shutdown() {
    imports.reset();
    metrics.shutdown();
    environment.reset();
    activeEnvironment.clear();
    destroyThumbnailFBO();
    for (auto& kv : thumbnailCache) {
        if (kv.second) glDeleteTextures(1, &kv.second);
    }
    thumbnailCache.clear();
    for (auto& kv : shapeThumbnailCache) {
        if (kv.second) glDeleteTextures(1, &kv.second);
    }
    shapeThumbnailCache.clear();

    destroyFramebuffers();
    if (depthMap) { glDeleteTextures(1, &depthMap); depthMap = 0; }
    if (depthFBO) { glDeleteFramebuffers(1, &depthFBO); depthFBO = 0; }
    if (customSkyboxTex) { glDeleteTextures(1, &customSkyboxTex); customSkyboxTex = 0; }

    for (auto& kv : textureCache) {
        if (kv.second) glDeleteTextures(1, &kv.second);
    }
    textureCache.clear();

    for (auto& kv : modelCache) {
        for (auto& m : kv.second.meshes) {
            if (m.VAO) glDeleteVertexArrays(1, &m.VAO);
            if (m.VBO) glDeleteBuffers(1, &m.VBO);
            if (m.EBO) glDeleteBuffers(1, &m.EBO);
        }
    }
    modelCache.clear();

    for (auto& kv : softMeshCache) {
        if (kv.second.VAO) glDeleteVertexArrays(1, &kv.second.VAO);
        if (kv.second.VBO) glDeleteBuffers(1, &kv.second.VBO);
    }
    softMeshCache.clear();

    destroyGeometry();
    clearMaterials();

    depthShader.reset();
    skyShader.reset();
    surfaceShader.reset();
    starShader.reset();
    volumetricShader.reset();
    compositeShader.reset();
    gizmoShader.reset();
    workplaneShader.reset();selectionShader.reset();
    particleShader.reset();
    jellyShader.reset();
}

void RenderSystem::resize(int width, int height) {
    if (width <= 0 || height <= 0) return;
    if (width == fbWidth && height == fbHeight) return;
    createFramebuffers(width, height);
}

std::vector<Shader*> RenderSystem::getEditableShaders() {
    if (environment) return environment->shaders();
    return {
        surfaceShader.get(),
        jellyShader.get(),
        volumetricShader.get(),
        skyShader.get(),
        compositeShader.get(),
        starShader.get()
    };
}

bool RenderSystem::reloadAllShaders(std::string* outError) {
    materials.clear();
    std::string combined;
    bool allOk = true;
    Shader* list[] = {
        depthShader.get(), skyShader.get(), surfaceShader.get(),
        starShader.get(), volumetricShader.get(), compositeShader.get(), gizmoShader.get(),
        particleShader.get(), jellyShader.get(),workplaneShader.get(),selectionShader.get()
    };
    for (Shader* s : list) {
        if (!s) continue;
        std::string err;
        if (!s->reloadFromFiles(&err)) {
            allOk = false;
            combined += err + "\n";
        }
    }
    if (environment && !environment->reload(combined)) allOk = false;
    if (outError) *outError = combined;
    return allOk;
}

void RenderSystem::syncSoftMeshes(const World& world) {
    for (const auto& obj : world.getObjects()) {
        if (!obj.softbody.enabled || obj.softbody.renderVerts.empty()) continue;
        auto& gpu = softMeshCache[obj.id];
        if (gpu.VAO == 0) {
            glGenVertexArrays(1, &gpu.VAO);
            glGenBuffers(1, &gpu.VBO);
            glBindVertexArray(gpu.VAO);
            glBindBuffer(GL_ARRAY_BUFFER, gpu.VBO);
            glEnableVertexAttribArray(0);
            glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, sizeof(SoftRenderVert), (void*)offsetof(SoftRenderVert, pos));
            glEnableVertexAttribArray(1);
            glVertexAttribPointer(1, 3, GL_FLOAT, GL_FALSE, sizeof(SoftRenderVert), (void*)offsetof(SoftRenderVert, normal));
            glEnableVertexAttribArray(2);
            glVertexAttribPointer(2, 2, GL_FLOAT, GL_FALSE, sizeof(SoftRenderVert), (void*)offsetof(SoftRenderVert, uv));
            glBindVertexArray(0);
        }
        size_t needed = obj.softbody.renderVerts.size();
        glBindBuffer(GL_ARRAY_BUFFER, gpu.VBO);
        if (needed > gpu.vertCapacity) {
            gpu.vertCapacity = needed + 64;
            glBufferData(GL_ARRAY_BUFFER, gpu.vertCapacity * sizeof(SoftRenderVert), nullptr, GL_DYNAMIC_DRAW);
        }
        glBufferSubData(GL_ARRAY_BUFFER, 0, needed * sizeof(SoftRenderVert), obj.softbody.renderVerts.data());
        gpu.vertCount = static_cast<unsigned int>(needed);
    }
}

void RenderSystem::drawSoftMesh(int objId) const {
    auto it = softMeshCache.find(objId);
    if (it == softMeshCache.end() || it->second.VAO == 0 || it->second.vertCount == 0) return;
    glBindVertexArray(it->second.VAO);
    submitArrays(GL_TRIANGLES, 0, it->second.vertCount);
}

bool RenderSystem::loadCustomSkybox(const std::string& folderPath) {
    if (!fs::exists(folderPath)) return false;
    const char* faceNames[] = { "right", "left", "top", "bottom", "front", "back" };
    const char* exts[] = { ".png", ".jpg", ".jpeg" };

    unsigned int tex = 0;
    glGenTextures(1, &tex);
    glBindTexture(GL_TEXTURE_CUBE_MAP, tex);

    int loaded = 0,faceSize=0;
    for (int i = 0; i < 6; ++i) {
        std::string foundPath;
        for (const char* ext : exts) {
            std::string p = folderPath + "/" + faceNames[i] + ext;
            if (fs::exists(p)) { foundPath = p; break; }
        }
        if (foundPath.empty()) continue;

        int w = 0, h = 0, ch = 0;
        unsigned char* data = stbi_load(foundPath.c_str(), &w, &h, &ch, 4);
        if (data) {
            if(w!=h || (faceSize && w!=faceSize)){stbi_image_free(data);break;}
            faceSize=w;
            glTexImage2D(GL_TEXTURE_CUBE_MAP_POSITIVE_X+i,0,GL_SRGB8_ALPHA8,w,h,0,GL_RGBA,GL_UNSIGNED_BYTE,data);
            stbi_image_free(data);
            loaded++;
        }
    }

    if (loaded < 6) {
        glDeleteTextures(1, &tex);
        return false;
    }

    glGenerateMipmap(GL_TEXTURE_CUBE_MAP);
    skyLod=std::floor(std::log2(float(faceSize)));
    glTexParameteri(GL_TEXTURE_CUBE_MAP, GL_TEXTURE_MIN_FILTER, GL_LINEAR_MIPMAP_LINEAR);
    glTexParameteri(GL_TEXTURE_CUBE_MAP, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_CUBE_MAP, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_CUBE_MAP, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_CUBE_MAP, GL_TEXTURE_WRAP_R, GL_CLAMP_TO_EDGE);

    if (customSkyboxTex) glDeleteTextures(1, &customSkyboxTex);
    customSkyboxTex = tex;
    loadedSkyboxFolder = folderPath;
    settings.skyboxFolder = folderPath;
    return true;
}

void RenderSystem::initThumbnailFBO() {
    if (thumbFBO != 0) return;
    glGenFramebuffers(1, &thumbFBO);
    glBindFramebuffer(GL_FRAMEBUFFER, thumbFBO);

    glGenRenderbuffers(1, &thumbDepthRB);
    glBindRenderbuffer(GL_RENDERBUFFER, thumbDepthRB);
    glRenderbufferStorage(GL_RENDERBUFFER, GL_DEPTH_COMPONENT24, 128, 128);
    glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_DEPTH_ATTACHMENT, GL_RENDERBUFFER, thumbDepthRB);

    glBindFramebuffer(GL_FRAMEBUFFER, 0);
}

void RenderSystem::destroyThumbnailFBO() {
    if (thumbDepthRB) { glDeleteRenderbuffers(1, &thumbDepthRB); thumbDepthRB = 0; }
    if (thumbFBO) { glDeleteFramebuffers(1, &thumbFBO); thumbFBO = 0; }
}

void RenderSystem::drawPrimitive(ObjectShape shape) const {
    if (shape == ObjectShape::Sphere) {
        glBindVertexArray(sphereVAO);
        submitElements(GL_TRIANGLES, sphereIndexCount, GL_UNSIGNED_INT, 0);
    } else if (shape == ObjectShape::Plane) {
        glBindVertexArray(planeVAO);
        submitArrays(GL_TRIANGLES, 0, 6);
    } else if (shape == ObjectShape::Cylinder) {
        glBindVertexArray(cylVAO);
        submitElements(GL_TRIANGLES, cylIndexCount, GL_UNSIGNED_INT, 0);
    } else {
        glBindVertexArray(cubeVAO);
        submitArrays(GL_TRIANGLES, 0, 36);
    }
}

unsigned int RenderSystem::getOrRenderShapeThumbnail(ObjectShape shape) {
    int shapeId = static_cast<int>(shape);
    auto it = shapeThumbnailCache.find(shapeId);
    if (it != shapeThumbnailCache.end()) return it->second;

    initThumbnailFBO();
    if (!thumbFBO || !surfaceShader) return 0;

    GLint prevFBO = 0;
    glGetIntegerv(GL_FRAMEBUFFER_BINDING, &prevFBO);
    GLint prevViewport[4];
    glGetIntegerv(GL_VIEWPORT, prevViewport);

    unsigned int tex = 0;
    glGenTextures(1, &tex);
    glBindTexture(GL_TEXTURE_2D, tex);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8, 128, 128, 0, GL_RGBA, GL_UNSIGNED_BYTE, nullptr);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);

    glBindFramebuffer(GL_FRAMEBUFFER, thumbFBO);
    glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, tex, 0);
    glViewport(0, 0, 128, 128);

    glClearColor(0.12f, 0.14f, 0.18f, 1.0f);
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
    glEnable(GL_DEPTH_TEST);
    glDepthFunc(GL_LESS);

    glm::vec3 camPos(1.8f, 1.3f, 2.1f);
    glm::mat4 view = glm::lookAt(camPos, glm::vec3(0.0f, 0.0f, 0.0f), glm::vec3(0.0f, 1.0f, 0.0f));
    glm::mat4 proj = glm::perspective(glm::radians(45.0f), 1.0f, 0.1f, 20.0f);

    surfaceShader->use();
    surfaceShader->setInt("diagnostic",0);
    surfaceShader->setInt("skyRadiance",5);
    surfaceShader->setInt("illumination",2);
    surfaceShader->setBool("packedPbr",false);
    surfaceShader->setInt("uNumLights",0);
    surfaceShader->setMat4("projection", proj);
    surfaceShader->setMat4("view", view);
    surfaceShader->setMat4("model", glm::mat4(1.0f));
    surfaceShader->setVec3("viewPos", camPos);
    surfaceShader->setVec3("lightPos", glm::vec3(3.0f, 4.0f, 3.5f));
    surfaceShader->setVec3("lightColor", glm::vec3(1.0f, 0.98f, 0.94f));
    surfaceShader->setFloat("lightIntensity", 4.5f);
    surfaceShader->setVec3("albedo", glm::vec3(0.38f, 0.65f, 0.95f));
    surfaceShader->setFloat("roughness", 0.40f);
    surfaceShader->setFloat("metallic", 0.25f);
    surfaceShader->setVec3("emissionColor", glm::vec3(0.0f));
    surfaceShader->setFloat("emissionStrength", 0.0f);
    surfaceShader->setBool("hasAlbedoMap", false);
    surfaceShader->setBool("hasNormalMap", false);
    surfaceShader->setBool("hasRoughnessMap", false);
    surfaceShader->setBool("shadowsEnabled", false);
    surfaceShader->setVec2("uvTiling", glm::vec2(1.0f, 1.0f));

    drawPrimitive(shape);

    glBindFramebuffer(GL_FRAMEBUFFER, prevFBO);
    glViewport(prevViewport[0], prevViewport[1], prevViewport[2], prevViewport[3]);

    shapeThumbnailCache[shapeId] = tex;
    return tex;
}

unsigned int RenderSystem::getOrRenderModelThumbnail(const std::string& path) {
    if (path.empty()) return 0;
    auto it = thumbnailCache.find(path);
    if (it != thumbnailCache.end()) return it->second;

    const ModelAsset* mdl = getOrLoadModel(path,false);
    if (!mdl || mdl->meshes.empty()) {
        return getOrRenderShapeThumbnail(ObjectShape::Box);
    }

    initThumbnailFBO();
    if (!thumbFBO || !surfaceShader) return 0;

    GLint prevFBO = 0;
    glGetIntegerv(GL_FRAMEBUFFER_BINDING, &prevFBO);
    GLint prevViewport[4];
    glGetIntegerv(GL_VIEWPORT, prevViewport);

    unsigned int tex = 0;
    glGenTextures(1, &tex);
    glBindTexture(GL_TEXTURE_2D, tex);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8, 128, 128, 0, GL_RGBA, GL_UNSIGNED_BYTE, nullptr);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);

    glBindFramebuffer(GL_FRAMEBUFFER, thumbFBO);
    glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, tex, 0);
    glViewport(0, 0, 128, 128);

    glClearColor(0.12f, 0.14f, 0.18f, 1.0f);
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
    glEnable(GL_DEPTH_TEST);
    glDepthFunc(GL_LESS);

    glm::vec3 minB(1e9f), maxB(-1e9f);
    for (const auto& rm : mdl->rawMeshes) {
        for (const auto& p : rm.positions) {
            minB = glm::min(minB, p);
            maxB = glm::max(maxB, p);
        }
    }
    if (minB.x > maxB.x) {
        minB = glm::vec3(-1.0f);
        maxB = glm::vec3(1.0f);
    }
    glm::vec3 center = (minB + maxB) * 0.5f;
    glm::vec3 diag = maxB - minB;
    float radius = glm::length(diag) * 0.5f;
    if (radius < 0.05f) radius = 1.0f;

    glm::vec3 camPos = center + glm::vec3(radius * 1.35f, radius * 0.95f, radius * 1.55f);
    glm::mat4 view = glm::lookAt(camPos, center, glm::vec3(0.0f, 1.0f, 0.0f));
    glm::mat4 proj = glm::perspective(glm::radians(45.0f), 1.0f, radius * 0.05f, radius * 8.0f);

    surfaceShader->use();
    surfaceShader->setInt("diagnostic",0);
    surfaceShader->setInt("skyRadiance",5);
    surfaceShader->setInt("illumination",2);
    surfaceShader->setBool("packedPbr",false);
    surfaceShader->setInt("uNumLights",0);
    surfaceShader->setMat4("projection", proj);
    surfaceShader->setMat4("view", view);
    surfaceShader->setMat4("model", glm::mat4(1.0f));
    surfaceShader->setVec3("viewPos", camPos);
    surfaceShader->setVec3("lightPos", center + glm::vec3(radius * 2.5f, radius * 3.5f, radius * 2.8f));
    surfaceShader->setVec3("lightColor", glm::vec3(1.0f, 0.98f, 0.94f));
    surfaceShader->setFloat("lightIntensity", 4.5f);
    surfaceShader->setFloat("roughness", 0.50f);
    surfaceShader->setFloat("metallic", 0.15f);
    surfaceShader->setVec3("emissionColor", glm::vec3(0.0f));
    surfaceShader->setFloat("emissionStrength", 0.0f);
    surfaceShader->setBool("hasNormalMap", false);
    surfaceShader->setBool("hasRoughnessMap", false);
    surfaceShader->setBool("shadowsEnabled", false);
    surfaceShader->setVec2("uvTiling", glm::vec2(1.0f, 1.0f));

    for (const auto& mb : mdl->meshes) {
        surfaceShader->setVec3("albedo", mb.tint * glm::vec3(0.85f, 0.85f, 0.88f));
        unsigned int diffuseTex = mb.diffuseTex;
        surfaceShader->setBool("hasAlbedoMap", diffuseTex != 0);
        if (diffuseTex != 0) {
            glActiveTexture(GL_TEXTURE1);
            glBindTexture(GL_TEXTURE_2D, diffuseTex);
            surfaceShader->setInt("albedoMap", 1);
        }
        glBindVertexArray(mb.VAO);
        submitElements(GL_TRIANGLES, mb.indexCount, GL_UNSIGNED_INT, 0);
    }
    glBindVertexArray(0);

    glBindFramebuffer(GL_FRAMEBUFFER, prevFBO);
    glViewport(prevViewport[0], prevViewport[1], prevViewport[2], prevViewport[3]);

    thumbnailCache[path] = tex;
    return tex;
}

unsigned int RenderSystem::getOrRenderPrefabThumbnail(const std::string& prefabPath, World& tempWorld) {
    if (prefabPath.empty()) return 0;
    auto it = thumbnailCache.find(prefabPath);
    if (it != thumbnailCache.end()) return it->second;

    initThumbnailFBO();
    if (!thumbFBO || !surfaceShader) return 0;

    GLint prevFBO = 0;
    glGetIntegerv(GL_FRAMEBUFFER_BINDING, &prevFBO);
    GLint prevViewport[4];
    glGetIntegerv(GL_VIEWPORT, prevViewport);

    unsigned int tex = 0;
    glGenTextures(1, &tex);
    glBindTexture(GL_TEXTURE_2D, tex);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8, 128, 128, 0, GL_RGBA, GL_UNSIGNED_BYTE, nullptr);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);

    glBindFramebuffer(GL_FRAMEBUFFER, thumbFBO);
    glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, tex, 0);
    glViewport(0, 0, 128, 128);

    glClearColor(0.10f, 0.14f, 0.22f, 1.0f);
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
    glEnable(GL_DEPTH_TEST);
    glDepthFunc(GL_LESS);

    glm::vec3 camPos(1.8f, 1.3f, 2.1f);
    glm::mat4 view = glm::lookAt(camPos, glm::vec3(0.0f, 0.0f, 0.0f), glm::vec3(0.0f, 1.0f, 0.0f));
    glm::mat4 proj = glm::perspective(glm::radians(45.0f), 1.0f, 0.1f, 20.0f);

    surfaceShader->use();
    surfaceShader->setInt("diagnostic",0);
    surfaceShader->setInt("skyRadiance",5);
    surfaceShader->setInt("illumination",2);
    surfaceShader->setBool("packedPbr",false);
    surfaceShader->setInt("uNumLights",0);
    surfaceShader->setMat4("projection", proj);
    surfaceShader->setMat4("view", view);
    surfaceShader->setMat4("model", glm::mat4(1.0f));
    surfaceShader->setVec3("viewPos", camPos);
    surfaceShader->setVec3("lightPos", glm::vec3(3.0f, 4.0f, 3.5f));
    surfaceShader->setVec3("lightColor", glm::vec3(0.95f, 0.98f, 1.0f));
    surfaceShader->setFloat("lightIntensity", 4.5f);
    surfaceShader->setVec3("albedo", glm::vec3(0.20f, 0.75f, 0.92f));
    surfaceShader->setFloat("roughness", 0.35f);
    surfaceShader->setFloat("metallic", 0.50f);
    surfaceShader->setVec3("emissionColor", glm::vec3(0.05f, 0.15f, 0.25f));
    surfaceShader->setFloat("emissionStrength", 0.4f);
    surfaceShader->setBool("hasAlbedoMap", false);
    surfaceShader->setBool("hasNormalMap", false);
    surfaceShader->setBool("hasRoughnessMap", false);
    surfaceShader->setBool("shadowsEnabled", false);
    surfaceShader->setVec2("uvTiling", glm::vec2(1.0f, 1.0f));

    drawPrimitive(ObjectShape::Box);

    glBindFramebuffer(GL_FRAMEBUFFER, prevFBO);
    glViewport(prevViewport[0], prevViewport[1], prevViewport[2], prevViewport[3]);

    thumbnailCache[prefabPath] = tex;
    return tex;
}

void RenderSystem::renderDecals(const World& world, const glm::mat4& view, const glm::mat4& projection) {
    const auto& decals = world.getDecals();
    if (decals.empty() || !surfaceShader || !planeVAO) return;

    glEnable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
    glDepthMask(GL_FALSE);
    glEnable(GL_POLYGON_OFFSET_FILL);
    const bool cull=glIsEnabled(GL_CULL_FACE);
    glDisable(GL_CULL_FACE);
    glPolygonOffset(-2.0f, -2.0f);

    surfaceShader->use();
    surfaceShader->setInt("diagnostic",0);
    surfaceShader->setInt("skyRadiance",5);
    surfaceShader->setInt("illumination",2);
    surfaceShader->setBool("packedPbr",false);
    surfaceShader->setInt("uNumLights",0);
    surfaceShader->setMat4("projection", projection);
    surfaceShader->setMat4("view", view);
    surfaceShader->setBool("hasNormalMap", false);
    surfaceShader->setBool("hasRoughnessMap", false);
    surfaceShader->setBool("shadowsEnabled", false);
    surfaceShader->setVec3("emissionColor", glm::vec3(0.0f));
    surfaceShader->setFloat("emissionStrength", 0.0f);

    glBindVertexArray(planeVAO);
    for (const auto& d : decals) {
        float alpha = std::clamp(d.lifetime / (d.maxLifetime * 0.15f), 0.0f, 1.0f) * d.color.a;
        if (alpha <= 0.001f) continue;

        glm::vec3 position = d.position;
        glm::vec3 normal = d.normal;
        if (d.owner) {
            if (!world.isGloballyActive(d.owner)) continue;
            const auto model = world.getRenderMatrix(d.owner);
            position = glm::vec3(model * glm::vec4(position, 1));
            normal = glm::transpose(glm::inverse(glm::mat3(model))) * normal;
        }
        normal = glm::normalize(normal);
        glm::vec3 up = (std::abs(normal.y) < 0.99f) ? glm::vec3(0, 1, 0) : glm::vec3(0, 0, 1);
        glm::vec3 right = glm::normalize(glm::cross(up, normal));
        up = glm::normalize(glm::cross(normal, right));

        glm::mat4 m(1.0f);
        m[0] = glm::vec4(right * d.size.x, 0.0f);
        m[1] = glm::vec4(normal * 0.005f, 0.0f);
        m[2] = glm::vec4(up * d.size.y, 0.0f);
        m[3] = glm::vec4(position + normal * 0.004f, 1.0f);

        surfaceShader->setMat4("model", m);
        surfaceShader->setVec3("albedo", glm::vec3(d.color));
        surfaceShader->setFloat("decalOpacity",alpha);
        surfaceShader->setFloat("roughness", 0.9f);
        surfaceShader->setFloat("metallic", 0.0f);

        unsigned int tex = 0;
        if (!d.texturePath.empty()) {
            tex = getOrLoadTexture2D(d.texturePath);
        }
        surfaceShader->setBool("hasAlbedoMap", tex != 0);
        if (tex != 0) {
            glActiveTexture(GL_TEXTURE1);
            glBindTexture(GL_TEXTURE_2D, tex);
            surfaceShader->setInt("albedoMap", 1);
        }
        submitArrays(GL_TRIANGLES, 0, 6);
    }
    glBindVertexArray(0);

    surfaceShader->setFloat("decalOpacity",0.f);
    if(cull)glEnable(GL_CULL_FACE);
    glDisable(GL_POLYGON_OFFSET_FILL);
    glDepthMask(GL_TRUE);
    glDisable(GL_BLEND);
}

void RenderSystem::updateCasters(const World& world,bool wait){
    size_t i=0;
    castersChanged=false;
    for(const auto& item:world.getObjects()){
        auto shape=item.mesh.shape;
        if(shape==ObjectShape::Empty || shape==ObjectShape::SetPiece || !item.mesh.enabled ||
            !item.mesh.castsShadow || !world.isGloballyActive(item.id))continue;
        bool soft=item.softbody.enabled && !item.softbody.renderVerts.empty();
        const ModelAsset* asset=nullptr;
        if(!soft && shape==ObjectShape::CustomModel){
            asset=getOrLoadModel(item.mesh.modelPath,wait);
            if(!asset || asset->meshes.empty())continue;
        }
        Caster entry{item.id,shape,soft?glm::mat4(1):world.getRenderMatrix(item.id),asset,soft};
        if(i>=sceneCasters.size()){
            sceneCasters.push_back(entry);
            castersChanged=true;
        }else{
            auto& prev=sceneCasters[i];
            if(soft || prev.deforming || prev.id!=entry.id || prev.asset!=entry.asset ||
                prev.shape!=shape || prev.transform!=entry.transform)castersChanged=true;
            prev=entry;
        }
        ++i;
    }
    if(sceneCasters.size()!=i){sceneCasters.resize(i);castersChanged=true;}
}

void RenderSystem::drawCasters(const glm::mat4& vp){
    if(sceneCasters.empty())return;
    depthShader->use();
    depthShader->setMat4("lightSpaceMatrix",vp);
    for(const auto& caster:sceneCasters){
        depthShader->setMat4("model",caster.transform);
        if(caster.deforming){
            glDisable(GL_CULL_FACE);drawSoftMesh(caster.id);
            if(!environment)glEnable(GL_CULL_FACE);
        }else if(caster.asset){
            for(const auto& batch:caster.asset->meshes){
                glBindVertexArray(batch.VAO);
                submitElements(GL_TRIANGLES,batch.indexCount,GL_UNSIGNED_INT,0);
            }
        }else drawPrimitive(caster.shape);
    }
    glBindVertexArray(0);
}

void RenderSystem::render(const World& world, Camera& camera, float time, int width, int height,
                          bool toViewportTexture, int selectedObjectId,
                          int gizmoMode, int activeGizmoAxis, bool showGrid,
                          bool showEditorIcons, const CameraComponent* activeCamComp,
                          GameUISystem* uiSys, unsigned int outputFBO) {
    if (width <= 0 || height <= 0) return;
    metrics.begin();
    pumpImports();
    resize(width, height);
    syncSoftMeshes(world);
    if (environment && showEditorIcons) environment->prepareCatalog();

    if (settings.skyMode == 1 && settings.skyboxFolder != loadedSkyboxFolder) {
        loadCustomSkybox(settings.skyboxFolder);
    }

    metrics.mark(FrameMetrics::Depth);
    glm::vec3 lightPos = world.getLightPos();
    if(glm::dot(lightPos,lightPos)<1.e-7f)lightPos.y=.001f;
    const glm::vec3 lightColor = world.getLightColor()*settings.sunTint;
    const float lightIntensity = world.getLightIntensity()*settings.sunPower;

    glm::mat4 lightProj = glm::ortho(
        -settings.shadowOrthoSize, settings.shadowOrthoSize,
        -settings.shadowOrthoSize, settings.shadowOrthoSize,
        settings.lightNearPlane, settings.lightFarPlane
    );
    auto axis=std::abs(glm::normalize(lightPos).y)>.997f?glm::vec3(0,0,1):glm::vec3(0,1,0);
    glm::mat4 lightView = glm::lookAt(lightPos,glm::vec3(0),axis);
    glm::mat4 lightSpaceMatrix = lightProj * lightView;

    // 1. Orthographic shadow pass
    glFrontFace(GL_CCW);
    updateCasters(world,!toViewportTexture);
    if(environment)lightSpaceMatrix=environment->sunlightMatrix();
    else if(settings.shadowsEnabled){
        glViewport(0,0,SHADOW_SIZE,SHADOW_SIZE);
        glBindFramebuffer(GL_FRAMEBUFFER,depthFBO);
        glDepthMask(GL_TRUE);
        glClear(GL_DEPTH_BUFFER_BIT);
        glEnable(GL_DEPTH_TEST);
        glEnable(GL_CULL_FACE);glCullFace(GL_BACK);
        drawCasters(lightSpaceMatrix);
    }

    // 2. Scene HDR Pass
    if(!environment)metrics.mark(FrameMetrics::Geometry);
    glBindFramebuffer(GL_FRAMEBUFFER, hdrFBO);
    glViewport(0, 0, fbWidth, fbHeight);
    glClearColor(0.01f, 0.012f, 0.02f, 1.0f);
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);

    float nearP = 0.1f;
    if (environment) nearP = 0.035f;
    float farP = 250.0f;
    float aspect = static_cast<float>(fbWidth) / static_cast<float>(fbHeight);
    bool useOrtho = false;
    float orthoSz = 10.0f;
    if (activeCamComp && !showEditorIcons) {
        nearP = std::max(0.01f, activeCamComp->nearPlane);
        farP = std::max(nearP + 1.0f, activeCamComp->farPlane);
        useOrtho = activeCamComp->orthographic;
        orthoSz = std::max(0.5f, activeCamComp->orthoSize);
    }

    glm::mat4 projection = useOrtho
        ? glm::ortho(-orthoSz * aspect, orthoSz * aspect, -orthoSz, orthoSz, nearP, farP)
        : glm::perspective(glm::radians(camera.Zoom), aspect, nearP, farP);
    glm::mat4 view = camera.GetViewMatrix();

    if (environment) {
        environment->sync(world);
        environment->draw(settings, camera, projection, view, fbWidth, fbHeight, hdrFBO, time);
    } else {
        // Skybox (viewed from inside cube -> disable culling)
        glDisable(GL_CULL_FACE);
        glDepthFunc(GL_LEQUAL);
        skyShader->use();
        skyShader->setMat4("projection", projection);
        skyShader->setMat4("view", view);
        skyShader->setFloat("uTime", time);
        skyShader->setFloat("starDensity", settings.starDensity);
        skyShader->setFloat("nebulaIntensity", settings.nebulaIntensity);
        skyShader->setVec3("spaceBgColor", settings.spaceBgColor);
        skyShader->setInt("skyMode",settings.skyMode==2?2:(settings.skyMode==1 && customSkyboxTex!=0)?1:0);
        if (customSkyboxTex != 0) {
            glActiveTexture(GL_TEXTURE0);
            glBindTexture(GL_TEXTURE_CUBE_MAP, customSkyboxTex);
            skyShader->setInt("customSkybox", 0);
        }
        glBindVertexArray(skyboxVAO);
        submitArrays(GL_TRIANGLES, 0, 36);
        glDepthFunc(GL_LESS);
    }

    // One-sided object rendering (backface culling)
    glEnable(GL_CULL_FACE);
    glCullFace(GL_BACK);

    // Gather up to 8 dynamic LightComponents
    int numExtraLights = 0;
    int lTypes[8] = {};
    glm::vec3 lPos[8] = {};
    glm::vec3 lDir[8] = {};
    glm::vec3 lCol[8] = {};
    float lInt[8] = {};
    float lRange[8] = {};
    float lSpot[8] = {};

    for (const auto& obj : world.getObjects()) {
        if (!obj.light.enabled || numExtraLights>=8 || !world.isGloballyActive(obj.id)) continue;
        lTypes[numExtraLights] = static_cast<int>(obj.light.type);
        lPos[numExtraLights] = world.getWorldPosition(obj.id);
        lDir[numExtraLights] = world.getWorldForward(obj.id);
        lCol[numExtraLights] = obj.light.color;
        lInt[numExtraLights] = obj.light.intensity;
        lRange[numExtraLights] = obj.light.range;
        lSpot[numExtraLights] = std::cos(glm::radians(obj.light.spotCutoffDeg));
        numExtraLights++;
    }

    // A material shares lighting with the stock shader. Upload frame uniforms once
    // per program and bind per-material images only on program changes.
    auto setLighting=[&](Shader& shader){
        shader.use();
        shader.setInt("diagnostic",settings.diagnostic);
        shader.setInt("skyRadiance",5);
        shader.setFloat("skyMaxLod",skyLod);
        shader.setInt("illumination",environment || settings.skyMode==2?2:
                              (settings.skyMode==1 && customSkyboxTex)?1:0);
        glActiveTexture(GL_TEXTURE5);
        glBindTexture(GL_TEXTURE_CUBE_MAP,customSkyboxTex);
        glEnable(GL_TEXTURE_CUBE_MAP_SEAMLESS);
        shader.setFloat("uTime", time);
        shader.setMat4("projection", projection);
        shader.setMat4("view", view);
        shader.setMat4("lightSpaceMatrix", lightSpaceMatrix);
        shader.setVec3("lightPos", lightPos);
        shader.setVec3("viewPos", camera.Position);
        shader.setVec3("lightColor", lightColor);
        shader.setFloat("lightIntensity", lightIntensity);
        shader.setBool("shadowsEnabled", settings.shadowsEnabled);

        shader.setInt("uNumLights", numExtraLights);
        if (numExtraLights > 0) {
            glUniform1iv(shader.location("uLightType"), numExtraLights, lTypes);
            glUniform3fv(shader.location("uLightPos"), numExtraLights, &lPos[0][0]);
            glUniform3fv(shader.location("uLightDir"), numExtraLights, &lDir[0][0]);
            glUniform3fv(shader.location("uLightColor"), numExtraLights, &lCol[0][0]);
            glUniform1fv(shader.location("uLightIntensity"), numExtraLights, lInt);
            glUniform1fv(shader.location("uLightRange"), numExtraLights, lRange);
            glUniform1fv(shader.location("uLightSpotCos"), numExtraLights, lSpot);
        }

        glActiveTexture(GL_TEXTURE0);
        glBindTexture(GL_TEXTURE_2D, depthMap);
        shader.setInt("shadowMap", 0);
        shader.setInt("albedoMap", 1);
        shader.setInt("normalMap", 2);
        shader.setInt("roughnessMap", 3);

        shader.setBool("materialPreview",false);
        if(environment)environment->bindReceiver(shader,settings.flashlight);
    };
    setLighting(*surfaceShader);
    Shader* bound=surfaceShader.get();
    std::vector<Shader*> litPrograms;
    glDisable(GL_BLEND);
    bool hasTranslucentJelly = false;
    for (const auto& obj : world.getObjects()) {
        if (obj.mesh.shape>=ObjectShape::SetPiece) continue;
        if (!world.isGloballyActive(obj.id) || !obj.mesh.enabled) continue;
        if (obj.softbody.enabled && !obj.softbody.renderVerts.empty()) {
            if (obj.softbody.opacity < 0.985f) {
                hasTranslucentJelly = true;
                continue;
            }
        }

        glm::mat4 modelMat = obj.softbody.enabled ? glm::mat4(1.0f) : world.getRenderMatrix(obj.id);
        auto* material=materialFor(obj.mesh.materialGraph);
        Shader* shader=material?material->shader.get():surfaceShader.get();
        if(bound!=shader){
            if(material && std::find(litPrograms.begin(),litPrograms.end(),shader)==litPrograms.end()){
                setLighting(*shader);
                litPrograms.push_back(shader);
            }else shader->use();
            if(material)bindMaterial(*material,!toViewportTexture);
            bound=shader;
        }
        if(environment)environment->bindProbe(*shader,world.getWorldPosition(obj.id));
        shader->setMat4("model", modelMat);
        shader->setVec3("albedo", obj.mesh.albedo);
        shader->setFloat("roughness", obj.mesh.roughness);
        shader->setFloat("metallic", obj.mesh.metallic);
        shader->setVec3("emissionColor", obj.mesh.emissionColor);
        shader->setFloat("emissionStrength", obj.mesh.emissionStrength);
        shader->setVec2("uvTiling", obj.mesh.uvTiling);

        const auto* maps=environment && !obj.mesh.materialOverride.empty()
            ?environment->materialMaps(obj.mesh.materialOverride):nullptr;
        // The environment library owns BC7 sRGB albedo, normal and packed ORM.
        // Share the GPU images with user meshes instead of importing them twice.
        shader->setBool("packedPbr",maps!=nullptr);
        unsigned int overrideTex = maps?(*maps)[0]:getOrLoadTexture2D(obj.mesh.texturePath,!toViewportTexture);
        unsigned int nrmTex = maps?(*maps)[1]:getOrLoadTexture2D(obj.mesh.normalMapPath,!toViewportTexture);
        unsigned int rghTex = maps?(*maps)[2]:getOrLoadTexture2D(obj.mesh.roughnessMapPath,!toViewportTexture);

        shader->setBool("hasNormalMap", nrmTex != 0);
        if (nrmTex != 0) { glActiveTexture(GL_TEXTURE2); glBindTexture(GL_TEXTURE_2D, nrmTex); }
        shader->setBool("hasRoughnessMap", rghTex != 0);
        if (rghTex != 0) { glActiveTexture(GL_TEXTURE3); glBindTexture(GL_TEXTURE_2D, rghTex); }

        if (obj.softbody.enabled && !obj.softbody.renderVerts.empty()) {
            shader->setBool("hasAlbedoMap", overrideTex != 0);
            if (overrideTex != 0) { glActiveTexture(GL_TEXTURE1); glBindTexture(GL_TEXTURE_2D, overrideTex); }
            glDisable(GL_CULL_FACE);
            drawSoftMesh(obj.id);
        } else if (obj.mesh.shape == ObjectShape::CustomModel) {
            if (const ModelAsset* mdl = getOrLoadModel(obj.mesh.modelPath,!toViewportTexture)) {
                for (const auto& mb : mdl->meshes) {
                    shader->setVec3("albedo", overrideTex ? obj.mesh.albedo : obj.mesh.albedo * mb.tint);
                    unsigned int tex = overrideTex ? overrideTex : mb.diffuseTex;
                    shader->setBool("hasAlbedoMap", tex != 0);
                    if (tex != 0) { glActiveTexture(GL_TEXTURE1); glBindTexture(GL_TEXTURE_2D, tex); }
                    glBindVertexArray(mb.VAO);
                    submitElements(GL_TRIANGLES, mb.indexCount, GL_UNSIGNED_INT, 0);
                }
            }
        } else {
            shader->setBool("hasAlbedoMap", overrideTex != 0);
            if (overrideTex != 0) { glActiveTexture(GL_TEXTURE1); glBindTexture(GL_TEXTURE_2D, overrideTex); }
            drawPrimitive(obj.mesh.shape);
        }
    }

    if(environment){glBindSampler(0,0);glBindSampler(4,0);}
    // Translucent Gelatin / SoftBody Pass (Two-pass inner glow + outer wet Fresnel)
    if (hasTranslucentJelly && jellyShader) {
        jellyShader->use();
        jellyShader->setMat4("projection", projection);
        jellyShader->setMat4("view", view);
        jellyShader->setMat4("model", glm::mat4(1.0f));
        jellyShader->setMat4("lightSpaceMatrix", lightSpaceMatrix);
        jellyShader->setVec3("lightPos", lightPos);
        jellyShader->setVec3("viewPos", camera.Position);
        jellyShader->setVec3("lightColor", lightColor);
        jellyShader->setFloat("lightIntensity", lightIntensity);
        jellyShader->setBool("shadowsEnabled", settings.shadowsEnabled);
        jellyShader->setInt("uNumLights", numExtraLights);
        if (numExtraLights > 0) {
            glUniform1iv(glGetUniformLocation(jellyShader->ID, "uLightType"), numExtraLights, lTypes);
            glUniform3fv(glGetUniformLocation(jellyShader->ID, "uLightPos"), numExtraLights, &lPos[0][0]);
            glUniform3fv(glGetUniformLocation(jellyShader->ID, "uLightDir"), numExtraLights, &lDir[0][0]);
            glUniform3fv(glGetUniformLocation(jellyShader->ID, "uLightColor"), numExtraLights, &lCol[0][0]);
            glUniform1fv(glGetUniformLocation(jellyShader->ID, "uLightIntensity"), numExtraLights, lInt);
            glUniform1fv(glGetUniformLocation(jellyShader->ID, "uLightRange"), numExtraLights, lRange);
            glUniform1fv(glGetUniformLocation(jellyShader->ID, "uLightSpotCos"), numExtraLights, lSpot);
        }
        glActiveTexture(GL_TEXTURE0);
        glBindTexture(GL_TEXTURE_2D, depthMap);
        jellyShader->setInt("shadowMap", 0);
        jellyShader->setInt("albedoMap", 1);

        glEnable(GL_BLEND);
        glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
        glDepthMask(GL_FALSE);
        glEnable(GL_CULL_FACE);

        for (const auto& obj : world.getObjects()) {
            if (!world.isGloballyActive(obj.id) || !obj.mesh.enabled || !obj.softbody.enabled ||
                obj.softbody.renderVerts.empty() || obj.softbody.opacity >= 0.985f) {
                continue;
            }
            jellyShader->setVec3("albedo", obj.mesh.albedo);
            jellyShader->setFloat("roughness", obj.mesh.roughness);
            jellyShader->setFloat("metallic", obj.mesh.metallic);
            jellyShader->setVec3("emissionColor", obj.mesh.emissionColor);
            jellyShader->setFloat("emissionStrength", obj.mesh.emissionStrength);
            jellyShader->setVec2("uvTiling", obj.mesh.uvTiling);
            jellyShader->setFloat("sssStrength", obj.softbody.sssStrength);

            unsigned int overrideTex = getOrLoadTexture2D(obj.mesh.texturePath,!toViewportTexture);
            jellyShader->setBool("hasAlbedoMap", overrideTex != 0);
            if (overrideTex != 0) { glActiveTexture(GL_TEXTURE1); glBindTexture(GL_TEXTURE_2D, overrideTex); }

            // Back faces (inner core glow) then Front faces (wet clearcoat & Fresnel rim)
            jellyShader->setFloat("opacity", obj.softbody.opacity * 0.58f);
            glCullFace(GL_FRONT);
            drawSoftMesh(obj.id);

            jellyShader->setFloat("opacity", obj.softbody.opacity);
            glCullFace(GL_BACK);
            drawSoftMesh(obj.id);
        }

        glDisable(GL_CULL_FACE);
        glDepthMask(GL_TRUE);
        glDisable(GL_BLEND);
    }

    // Build a visibility-tested silhouette using the same depth and camera.
    bool hasOutline=false;
    if(toViewportTexture && selectedObjectId){
        const auto* sel=world.findById(selectedObjectId);
        if(sel && sel->mesh.enabled && sel->mesh.shape!=ObjectShape::Empty &&
           (sel->mesh.shape!=ObjectShape::SetPiece || (environment && environment->library().get(sel->mesh.part))) && world.isGloballyActive(sel->id)){
            if(!selectionFBO){
                glGenFramebuffers(1,&selectionFBO);
                glBindFramebuffer(GL_FRAMEBUFFER,selectionFBO);
                glGenTextures(1,&selectionTexture);
                glBindTexture(GL_TEXTURE_2D,selectionTexture);
                glTexImage2D(GL_TEXTURE_2D,0,GL_R8,fbWidth,fbHeight,0,GL_RED,GL_UNSIGNED_BYTE,nullptr);
                glTexParameteri(GL_TEXTURE_2D,GL_TEXTURE_MIN_FILTER,GL_LINEAR);
                glTexParameteri(GL_TEXTURE_2D,GL_TEXTURE_MAG_FILTER,GL_LINEAR);
                glTexParameteri(GL_TEXTURE_2D,GL_TEXTURE_WRAP_S,GL_CLAMP_TO_EDGE);
                glTexParameteri(GL_TEXTURE_2D,GL_TEXTURE_WRAP_T,GL_CLAMP_TO_EDGE);
                glFramebufferTexture2D(GL_FRAMEBUFFER,GL_COLOR_ATTACHMENT0,GL_TEXTURE_2D,selectionTexture,0);
                glFramebufferTexture2D(GL_FRAMEBUFFER,GL_DEPTH_ATTACHMENT,GL_TEXTURE_2D,hdrDepthTex,0);
            }else glBindFramebuffer(GL_FRAMEBUFFER,selectionFBO);
            const float black[]={0,0,0,0};glClearBufferfv(GL_COLOR,0,black);
            glEnable(GL_DEPTH_TEST);glDepthMask(GL_FALSE);glDepthFunc(GL_LEQUAL);
            glDisable(GL_CULL_FACE);glDisable(GL_BLEND);
            glEnable(GL_POLYGON_OFFSET_FILL);glPolygonOffset(-.29f,-1.f);
            selectionShader->use();
            selectionShader->setMat4("projection",projection);
            selectionShader->setMat4("view",view);
            bool soft=sel->softbody.enabled && !sel->softbody.renderVerts.empty();
            auto transform=soft?glm::mat4(1):world.getRenderMatrix(sel->id);
            bool piece=sel->mesh.shape==ObjectShape::SetPiece;
            if(piece)transform=glm::translate(transform,-environment->library().get(sel->mesh.part)->center());
            selectionShader->setMat4("model",transform);
            if(piece)environment->drawSelection(sel->mesh.part);
            else if(soft)drawSoftMesh(sel->id);
            else if(sel->mesh.shape==ObjectShape::CustomModel){
                if(auto* mdl=getOrLoadModel(sel->mesh.modelPath,false)){
                    for(auto& batch:mdl->meshes){
                        glBindVertexArray(batch.VAO);
                        submitElements(GL_TRIANGLES,batch.indexCount,GL_UNSIGNED_INT,0);
                    }
                }
            }else drawPrimitive(sel->mesh.shape);
            glDisable(GL_POLYGON_OFFSET_FILL);
            glDepthFunc(GL_LESS);glDepthMask(GL_TRUE);
            glBindFramebuffer(GL_FRAMEBUFFER,hdrFBO);
            hasOutline=true;
        }
    }

    // Editor Light, Camera & ForceField Gizmo Icons
    if (showEditorIcons && gizmoShader) {
        gizmoShader->use();
        gizmoShader->setMat4("projection", projection);
        gizmoShader->setMat4("view", view);
        for (const auto& obj : world.getObjects()) {
            if(!obj.light.enabled && !obj.camera.enabled && !obj.forceField.enabled) continue;
            if (!world.isGloballyActive(obj.id)) continue;
            glm::vec3 wp = world.getWorldPosition(obj.id);
            float dist = std::max(1.5f, glm::length(wp - camera.Position));
            float icScale = std::clamp(dist * 0.085f, 0.35f, 1.4f);
            if (obj.light.enabled && gizmoLightVAO) {
                glm::mat4 m = glm::translate(glm::mat4(1.0f), wp);
                m = glm::scale(m, glm::vec3(icScale));
                gizmoShader->setMat4("model", m);
                glBindVertexArray(gizmoLightVAO);
                submitArrays(GL_LINES, 0, gizmoLightVertexCount);
            }
            if (obj.camera.enabled && gizmoCamVAO) {
                glm::mat4 m = glm::translate(glm::mat4(1.0f), wp);
                m = glm::rotate(m, glm::radians(-obj.rotation.y), glm::vec3(0, 1, 0));
                m = glm::rotate(m, glm::radians(obj.rotation.x), glm::vec3(1, 0, 0));
                m = glm::rotate(m, glm::radians(obj.rotation.z), glm::vec3(0, 0, 1));
                m = glm::scale(m, glm::vec3(icScale));
                gizmoShader->setMat4("model", m);
                glBindVertexArray(gizmoCamVAO);
                submitArrays(GL_LINES, 0, gizmoCamVertexCount);
            }
            if (obj.forceField.enabled && gizmoRotateVAO) {
                glm::mat4 m = glm::translate(glm::mat4(1.0f), wp);
                m = glm::scale(m, glm::vec3(std::max(0.2f, obj.forceField.radius)));
                gizmoShader->setMat4("model", m);
                glBindVertexArray(gizmoRotateVAO);
                submitArrays(GL_LINES, 0, gizmoRotateVertexCount);
            }
        }
        glBindVertexArray(0);
    }

    renderDecals(world, view, projection);

    // Particle Systems Pass (Glowing Camera-Facing 2D Billboards)
    bool hasParticles = false;
    for (const auto& obj : world.getObjects()) {
        if (world.isGloballyActive(obj.id) && obj.particles.enabled && !obj.particles.particles.empty()) {
            hasParticles = true;
            break;
        }
    }
    if (hasParticles && particleShader && quadVAO) {
        glEnable(GL_BLEND);
        glBlendFunc(GL_SRC_ALPHA, GL_ONE);
        glDepthMask(GL_FALSE);

        particleShader->use();
        particleShader->setMat4("projection", projection);
        particleShader->setMat4("view", view);

        glBindVertexArray(quadVAO);
        for (const auto& obj : world.getObjects()) {
            if (!world.isGloballyActive(obj.id) || !obj.particles.enabled) continue;
            
            unsigned int pTex = 0;
            if (!obj.particles.texturePath.empty()) {
                pTex = getOrLoadTexture2D(obj.particles.texturePath);
            }
            if (pTex != 0) {
                glActiveTexture(GL_TEXTURE0);
                glBindTexture(GL_TEXTURE_2D, pTex);
                particleShader->setInt("uParticleTex", 0);
                particleShader->setInt("uUseTexture", 1);
            } else {
                particleShader->setInt("uUseTexture", 0);
            }

            for (const auto& p : obj.particles.particles) {
                particleShader->setVec3("uCenter", p.position);
                particleShader->setFloat("uSize", p.size);
                particleShader->setVec4("uColor", p.color);
                submitArrays(GL_TRIANGLES, 0, 6);
            }
        }
        glBindVertexArray(0);

        glDepthMask(GL_TRUE);
        glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
    }

    metrics.mark(FrameMetrics::Composite);
    if (environment) {
        environment->finish(settings, hdrColorTex, hdrDepthTex, toViewportTexture ? viewportFBO : outputFBO);
    } else {
        if(settings.skyMode!=2 && settings.diagnostic==0){
        // Star emitter sphere at lightPos
        starShader->use();
        starShader->setFloat("uTime", time);
        glm::mat4 starModel = glm::translate(glm::mat4(1.0f), lightPos);
        starModel = glm::scale(starModel, glm::vec3(0.65f));
        starShader->setMat4("projection", projection);
        starShader->setMat4("view", view);
        starShader->setMat4("model", starModel);
        starShader->setVec3("viewPos", camera.Position);
        starShader->setVec3("lightColor", lightColor);
        starShader->setFloat("starBrightness", settings.starBrightness);
        glBindVertexArray(sphereVAO);
        submitElements(GL_TRIANGLES, sphereIndexCount, GL_UNSIGNED_INT, 0);
        }

        // 3. Volumetric Ray-Marching Pass (half-res)
        glDisable(GL_CULL_FACE);
        if (settings.volumetricEnabled) {
            int volW = std::max(1, fbWidth / 2);
            int volH = std::max(1, fbHeight / 2);
            glBindFramebuffer(GL_FRAMEBUFFER, volFBO);
            glViewport(0, 0, volW, volH);
            glClear(GL_COLOR_BUFFER_BIT);
            glDisable(GL_DEPTH_TEST);

            volumetricShader->use();
            volumetricShader->setFloat("uTime", time);
            glActiveTexture(GL_TEXTURE0);
            glBindTexture(GL_TEXTURE_2D, hdrDepthTex);
            volumetricShader->setInt("depthTexture", 0);
            glActiveTexture(GL_TEXTURE1);
            glBindTexture(GL_TEXTURE_2D, depthMap);
            volumetricShader->setInt("shadowMap", 1);

            glm::mat4 invVP = glm::inverse(projection * view);
            volumetricShader->setMat4("invViewProj", invVP);
            volumetricShader->setMat4("lightSpaceMatrix", lightSpaceMatrix);
            volumetricShader->setVec3("cameraPos", camera.Position);
            volumetricShader->setVec3("lightPos", lightPos);
            volumetricShader->setVec3("lightColor", lightColor);
            volumetricShader->setInt("numSteps", settings.volumetricSteps);
            volumetricShader->setFloat("scatteringG", settings.scatteringG);
            volumetricShader->setFloat("fogDensity", settings.fogDensity);
            volumetricShader->setFloat("volumetricIntensity", settings.volumetricIntensity);
            volumetricShader->setFloat("maxRayDistance", settings.maxRayDistance);
            volumetricShader->setBool("shadowsEnabled", settings.shadowsEnabled);
            volumetricShader->setBool("fogZoneEnabled", settings.fogZoneEnabled);
            volumetricShader->setVec3("fogZoneCenter", settings.fogZoneCenter);
            volumetricShader->setFloat("fogZoneRadius", settings.fogZoneRadius);
            volumetricShader->setFloat("fogZoneDensity", settings.fogZoneDensity);

            glBindVertexArray(quadVAO);
            submitArrays(GL_TRIANGLES, 0, 6);
            glEnable(GL_DEPTH_TEST);
        }

        // 4. Composite + FXAA + ACES Tone Mapping
        glBindFramebuffer(GL_FRAMEBUFFER, toViewportTexture ? viewportFBO : outputFBO);
        glViewport(0, 0, fbWidth, fbHeight);
        glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
        glDisable(GL_DEPTH_TEST);

        compositeShader->use();
        compositeShader->setFloat("uTime", time);
        glActiveTexture(GL_TEXTURE0);
        glBindTexture(GL_TEXTURE_2D, hdrColorTex);
        compositeShader->setInt("sceneColor", 0);
        glActiveTexture(GL_TEXTURE1);
        glBindTexture(GL_TEXTURE_2D, volColorTex);
        compositeShader->setInt("volumetricTex", 1);
        glActiveTexture(GL_TEXTURE2);
        glBindTexture(GL_TEXTURE_2D, hdrDepthTex);
        compositeShader->setInt("depthTex", 2);

        compositeShader->setBool("ssaoEnabled", settings.ssaoEnabled);
        compositeShader->setFloat("ssaoRadius", settings.ssaoRadius);
        compositeShader->setFloat("ssaoIntensity", settings.ssaoIntensity);
        compositeShader->setFloat("nearPlane",nearP);
        compositeShader->setFloat("farPlane",farP);
        compositeShader->setMat4("inverseProjection",glm::inverse(projection));
        compositeShader->setMat4("projectionMatrix",projection);
        compositeShader->setBool("isOrtho",useOrtho);
        bindCameraEffects(*compositeShader,settings);

        float effExposure = settings.exposure;
        float effVignette = settings.vignetteStrength;
        float effFisheye = settings.fisheye;
        float effChrom = settings.chromaticAberration;
        float effGrain = settings.filmGrain;
        float effBloom = .084f*settings.bloom;
        float effBloomThresh = 1.0f;
        float effContrast = 1.0f;
        float effSat = 1.0f;
        glm::vec3 effTint = glm::vec3(1.0f);
        float effPixelSize = 0.0f;
        float effScanlines = 0.0f;
        float effLetterbox = 0.0f;
        float effNightVision = 0.0f;
        float effSharpen = 0.0f;
        float effRadialBlur = 0.0f;

        if (activeCamComp) {
            for (const auto& fx : activeCamComp->effects) {
                if (!fx.enabled) continue;
                switch (fx.type) {
                    case CameraEffectType::Vignette:            effVignette = fx.intensity; break;
                    case CameraEffectType::ChromaticAberration: effChrom = fx.intensity; break;
                    case CameraEffectType::FilmGrain:           effGrain = fx.intensity; break;
                    case CameraEffectType::LensDistortion:      effFisheye = fx.intensity; break;
                    case CameraEffectType::Bloom:               effBloom = fx.intensity; effBloomThresh = fx.param1; break;
                    case CameraEffectType::ColorGrading:        effContrast = fx.intensity; effSat = fx.param1; effExposure *= fx.param2; effTint = fx.color; break;
                    case CameraEffectType::PixelateCRT:         effPixelSize = fx.intensity; effScanlines = fx.param1; break;
                    case CameraEffectType::Letterbox:           effLetterbox = fx.intensity; break;
                    case CameraEffectType::NightVision:         effNightVision = fx.intensity; break;
                    case CameraEffectType::Sharpen:             effSharpen = fx.intensity; break;
                    case CameraEffectType::RadialBlur:          effRadialBlur = fx.intensity; break;
                }
            }
        }

        compositeShader->setFloat("exposure", effExposure);
        compositeShader->setFloat("vignetteStrength", effVignette);
        compositeShader->setFloat("fisheye", effFisheye);
        compositeShader->setFloat("chromaticAberration", effChrom);
        compositeShader->setFloat("filmGrain", effGrain);
        compositeShader->setFloat("bloomIntensity", effBloom);
        compositeShader->setFloat("bloomThreshold", effBloomThresh);
        compositeShader->setFloat("contrast", effContrast);
        compositeShader->setFloat("saturation", effSat);
        compositeShader->setVec3("colorTint", effTint);
        compositeShader->setFloat("pixelSize", effPixelSize);
        compositeShader->setFloat("scanlines", effScanlines);
        compositeShader->setFloat("letterbox", effLetterbox);
        compositeShader->setFloat("nightVision", effNightVision);
        compositeShader->setFloat("sharpen", effSharpen);
        compositeShader->setFloat("radialBlur", effRadialBlur);
        compositeShader->setBool("volumetricEnabled", settings.volumetricEnabled);
        compositeShader->setBool("fxaaEnabled", settings.fxaaEnabled);

        glBindVertexArray(quadVAO);
        submitArrays(GL_TRIANGLES, 0, 6);
        glBindVertexArray(0);

    }
    // 5. 3D Gizmo on top (Move / Rotate Rings / Scale Cubes)
    metrics.mark(FrameMetrics::Overlay);
    if(toViewportTexture && ((showGrid && !settings.diagnostic) || hasOutline)){
        glDisable(GL_DEPTH_TEST);glDisable(GL_CULL_FACE);glEnable(GL_BLEND);
        glBlendFuncSeparate(GL_SRC_ALPHA,GL_ONE_MINUS_SRC_ALPHA,GL_ONE,GL_ONE_MINUS_SRC_ALPHA);
        workplaneShader->use();
        workplaneShader->setMat4("invViewProjection",glm::inverse(projection*view));
        workplaneShader->setVec3("cameraPos",camera.Position);
        workplaneShader->setBool("gridEnabled",showGrid && !settings.diagnostic);
        workplaneShader->setBool("wideLens",environment!=nullptr);
        workplaneShader->setFloat("distortion",(!environment || settings.bodyLens)?settings.fisheye:0.f);
        workplaneShader->setBool("outline",hasOutline);
        glActiveTexture(GL_TEXTURE0);glBindTexture(GL_TEXTURE_2D,hdrDepthTex);
        workplaneShader->setInt("cameraDepth",0);
        glActiveTexture(GL_TEXTURE1);glBindTexture(GL_TEXTURE_2D,selectionTexture);
        workplaneShader->setInt("selected",1);
        glBindVertexArray(quadVAO);submitArrays(GL_TRIANGLES,0,6);glBindVertexArray(0);
        glDisable(GL_BLEND);glActiveTexture(GL_TEXTURE0);
    }
    if (toViewportTexture && selectedObjectId != 0 && gizmoShader && !environment) {
        if (const SceneObject* sel = world.findById(selectedObjectId)) {
            glm::vec3 objWorldPos = world.getWorldPosition(sel->id);
            float dist = glm::length(objWorldPos - camera.Position);
            float gScale = std::max(0.5f, dist * 0.16f);

            glm::mat4 gizmoModel = glm::translate(glm::mat4(1.0f), objWorldPos);
            gizmoModel = glm::scale(gizmoModel, glm::vec3(gScale));

            gizmoShader->use();
            gizmoShader->setMat4("projection", projection);
            gizmoShader->setMat4("view", view);
            gizmoShader->setMat4("model", gizmoModel);

            glLineWidth(activeGizmoAxis >= 0 ? 4.0f : 3.0f);
            if (gizmoMode == 1) {
                glBindVertexArray(gizmoRotateVAO);
                submitArrays(GL_LINES, 0, gizmoRotateVertexCount);
            } else if (gizmoMode == 2) {
                glBindVertexArray(gizmoScaleVAO);
                submitArrays(GL_LINES, 0, gizmoScaleVertexCount);
            } else {
                glBindVertexArray(gizmoMoveVAO);
                submitArrays(GL_LINES, 0, 18);
            }
            glBindVertexArray(0);
            glLineWidth(1.0f);
        }
    }

    // 6. Custom OpenGL In-Game UI Overlay
    if (uiSys) {
        uiSys->render(world, *this, fbWidth, fbHeight);
    }

    glEnable(GL_DEPTH_TEST);
    if (toViewportTexture) glBindFramebuffer(GL_FRAMEBUFFER, outputFBO);
    metrics.end();
}

void RenderSystem::createShadowMap() {
    glGenFramebuffers(1, &depthFBO);
    glGenTextures(1, &depthMap);
    glBindTexture(GL_TEXTURE_2D, depthMap);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_DEPTH_COMPONENT32F, SHADOW_SIZE, SHADOW_SIZE, 0, GL_DEPTH_COMPONENT, GL_FLOAT, nullptr);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_BORDER);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_BORDER);
    float border[] = { 1.0f, 1.0f, 1.0f, 1.0f };
    glTexParameterfv(GL_TEXTURE_2D, GL_TEXTURE_BORDER_COLOR, border);

    glBindFramebuffer(GL_FRAMEBUFFER, depthFBO);
    glFramebufferTexture2D(GL_FRAMEBUFFER, GL_DEPTH_ATTACHMENT, GL_TEXTURE_2D, depthMap, 0);
    glDrawBuffer(GL_NONE);
    glReadBuffer(GL_NONE);
    glBindFramebuffer(GL_FRAMEBUFFER, 0);
}

void RenderSystem::createFramebuffers(int width, int height) {
    destroyFramebuffers();
    fbWidth = width;
    fbHeight = height;

    glGenFramebuffers(1, &hdrFBO);
    glBindFramebuffer(GL_FRAMEBUFFER, hdrFBO);

    glGenTextures(1, &hdrColorTex);
    glBindTexture(GL_TEXTURE_2D, hdrColorTex);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA16F, width, height, 0, GL_RGBA, GL_FLOAT, nullptr);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
    glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, hdrColorTex, 0);

    glGenTextures(1, &hdrDepthTex);
    glBindTexture(GL_TEXTURE_2D, hdrDepthTex);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_DEPTH_COMPONENT24, width, height, 0, GL_DEPTH_COMPONENT, GL_FLOAT, nullptr);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
    glFramebufferTexture2D(GL_FRAMEBUFFER, GL_DEPTH_ATTACHMENT, GL_TEXTURE_2D, hdrDepthTex, 0);

    int volW = std::max(1, width / 2);
    int volH = std::max(1, height / 2);
    glGenFramebuffers(1, &volFBO);
    glBindFramebuffer(GL_FRAMEBUFFER, volFBO);

    glGenTextures(1, &volColorTex);
    glBindTexture(GL_TEXTURE_2D, volColorTex);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA16F, volW, volH, 0, GL_RGBA, GL_FLOAT, nullptr);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
    glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, volColorTex, 0);

    glGenFramebuffers(1, &viewportFBO);
    glBindFramebuffer(GL_FRAMEBUFFER, viewportFBO);

    glGenTextures(1, &viewportColorTex);
    glBindTexture(GL_TEXTURE_2D, viewportColorTex);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8, width, height, 0, GL_RGBA, GL_UNSIGNED_BYTE, nullptr);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
    glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, viewportColorTex, 0);

    glBindFramebuffer(GL_FRAMEBUFFER, 0);
}

void RenderSystem::destroyFramebuffers() {
    if(selectionTexture){glDeleteTextures(1,&selectionTexture);selectionTexture=0;}
    if(selectionFBO){glDeleteFramebuffers(1,&selectionFBO);selectionFBO=0;}
    if (hdrColorTex) { glDeleteTextures(1, &hdrColorTex); hdrColorTex = 0; }
    if (hdrDepthTex) { glDeleteTextures(1, &hdrDepthTex); hdrDepthTex = 0; }
    if (hdrFBO) { glDeleteFramebuffers(1, &hdrFBO); hdrFBO = 0; }
    if (volColorTex) { glDeleteTextures(1, &volColorTex); volColorTex = 0; }
    if (volFBO) { glDeleteFramebuffers(1, &volFBO); volFBO = 0; }
    if (viewportColorTex) { glDeleteTextures(1, &viewportColorTex); viewportColorTex = 0; }
    if (viewportFBO) { glDeleteFramebuffers(1, &viewportFBO); viewportFBO = 0; }
}

void RenderSystem::createGeometry() {
    float cubeVerts[] = {
        -0.5f,-0.5f,-0.5f,  0, 0,-1,  0,0,  0.5f, 0.5f,-0.5f,  0, 0,-1,  1,1,  0.5f,-0.5f,-0.5f,  0, 0,-1,  1,0,
         0.5f, 0.5f,-0.5f,  0, 0,-1,  1,1, -0.5f,-0.5f,-0.5f,  0, 0,-1,  0,0, -0.5f, 0.5f,-0.5f,  0, 0,-1,  0,1,
        -0.5f,-0.5f, 0.5f,  0, 0, 1,  0,0,  0.5f,-0.5f, 0.5f,  0, 0, 1,  1,0,  0.5f, 0.5f, 0.5f,  0, 0, 1,  1,1,
         0.5f, 0.5f, 0.5f,  0, 0, 1,  1,1, -0.5f, 0.5f, 0.5f,  0, 0, 1,  0,1, -0.5f,-0.5f, 0.5f,  0, 0, 1,  0,0,
        -0.5f, 0.5f, 0.5f, -1, 0, 0,  1,0, -0.5f, 0.5f,-0.5f, -1, 0, 0,  1,1, -0.5f,-0.5f,-0.5f, -1, 0, 0,  0,1,
        -0.5f,-0.5f,-0.5f, -1, 0, 0,  0,1, -0.5f,-0.5f, 0.5f, -1, 0, 0,  0,0, -0.5f, 0.5f, 0.5f, -1, 0, 0,  1,0,
         0.5f, 0.5f, 0.5f,  1, 0, 0,  1,0,  0.5f,-0.5f,-0.5f,  1, 0, 0,  0,1,  0.5f, 0.5f,-0.5f,  1, 0, 0,  1,1,
         0.5f,-0.5f,-0.5f,  1, 0, 0,  0,1,  0.5f, 0.5f, 0.5f,  1, 0, 0,  1,0,  0.5f,-0.5f, 0.5f,  1, 0, 0,  0,0,
        -0.5f,-0.5f,-0.5f,  0,-1, 0,  0,1,  0.5f,-0.5f,-0.5f,  0,-1, 0,  1,1,  0.5f,-0.5f, 0.5f,  0,-1, 0,  1,0,
         0.5f,-0.5f, 0.5f,  0,-1, 0,  1,0, -0.5f,-0.5f, 0.5f,  0,-1, 0,  0,0, -0.5f,-0.5f,-0.5f,  0,-1, 0,  0,1,
        -0.5f, 0.5f,-0.5f,  0, 1, 0,  0,1,  0.5f, 0.5f, 0.5f,  0, 1, 0,  1,0,  0.5f, 0.5f,-0.5f,  0, 1, 0,  1,1,
         0.5f, 0.5f, 0.5f,  0, 1, 0,  1,0, -0.5f, 0.5f,-0.5f,  0, 1, 0,  0,1, -0.5f, 0.5f, 0.5f,  0, 1, 0,  0,0
    };
    glGenVertexArrays(1, &cubeVAO);
    glGenBuffers(1, &cubeVBO);
    glBindVertexArray(cubeVAO);
    glBindBuffer(GL_ARRAY_BUFFER, cubeVBO);
    glBufferData(GL_ARRAY_BUFFER, sizeof(cubeVerts), cubeVerts, GL_STATIC_DRAW);
    glEnableVertexAttribArray(0);
    glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, 8 * sizeof(float), (void*)0);
    glEnableVertexAttribArray(1);
    glVertexAttribPointer(1, 3, GL_FLOAT, GL_FALSE, 8 * sizeof(float), (void*)(3 * sizeof(float)));
    glEnableVertexAttribArray(2);
    glVertexAttribPointer(2, 2, GL_FLOAT, GL_FALSE, 8 * sizeof(float), (void*)(6 * sizeof(float)));

    std::vector<float> sVerts;
    std::vector<unsigned int> sIndices;
    const unsigned int X_SEG = 80, Y_SEG = 48;
    const float PI = 3.14159265359f;
    for (unsigned int y = 0; y <= Y_SEG; ++y) {
        for (unsigned int x = 0; x <= X_SEG; ++x) {
            float xSeg = static_cast<float>(x) / X_SEG;
            float ySeg = static_cast<float>(y) / Y_SEG;
            float nx = std::cos(xSeg * 2.0f * PI) * std::sin(ySeg * PI);
            float ny = std::cos(ySeg * PI);
            float nz = std::sin(xSeg * 2.0f * PI) * std::sin(ySeg * PI);
            sVerts.insert(sVerts.end(), { nx * 0.5f, ny * 0.5f, nz * 0.5f, nx, ny, nz, xSeg, ySeg });
        }
    }
    for (unsigned int y = 0; y < Y_SEG; ++y) {
        for (unsigned int x = 0; x < X_SEG; ++x) {
            unsigned int a = y * (X_SEG + 1) + x;
            unsigned int b = (y + 1) * (X_SEG + 1) + x;
            unsigned int c = (y + 1) * (X_SEG + 1) + (x + 1);
            unsigned int d = y * (X_SEG + 1) + (x + 1);
            sIndices.push_back(a); sIndices.push_back(d); sIndices.push_back(b);
            sIndices.push_back(b); sIndices.push_back(d); sIndices.push_back(c);
        }
    }
    sphereIndexCount = static_cast<unsigned int>(sIndices.size());
    glGenVertexArrays(1, &sphereVAO);
    glGenBuffers(1, &sphereVBO);
    glGenBuffers(1, &sphereEBO);
    glBindVertexArray(sphereVAO);
    glBindBuffer(GL_ARRAY_BUFFER, sphereVBO);
    glBufferData(GL_ARRAY_BUFFER, sVerts.size() * sizeof(float), sVerts.data(), GL_STATIC_DRAW);
    glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, sphereEBO);
    glBufferData(GL_ELEMENT_ARRAY_BUFFER, sIndices.size() * sizeof(unsigned int), sIndices.data(), GL_STATIC_DRAW);
    glEnableVertexAttribArray(0);
    glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, 8 * sizeof(float), (void*)0);
    glEnableVertexAttribArray(1);
    glVertexAttribPointer(1, 3, GL_FLOAT, GL_FALSE, 8 * sizeof(float), (void*)(3 * sizeof(float)));
    glEnableVertexAttribArray(2);
    glVertexAttribPointer(2, 2, GL_FLOAT, GL_FALSE, 8 * sizeof(float), (void*)(6 * sizeof(float)));

    float planeVerts[] = {
        -0.5f, 0, -0.5f,  0, 1, 0,  0, 0,
         0.5f, 0,  0.5f,  0, 1, 0,  1, 1,
         0.5f, 0, -0.5f,  0, 1, 0,  1, 0,
         0.5f, 0,  0.5f,  0, 1, 0,  1, 1,
        -0.5f, 0, -0.5f,  0, 1, 0,  0, 0,
        -0.5f, 0,  0.5f,  0, 1, 0,  0, 1
    };
    glGenVertexArrays(1, &planeVAO);
    glGenBuffers(1, &planeVBO);
    glBindVertexArray(planeVAO);
    glBindBuffer(GL_ARRAY_BUFFER, planeVBO);
    glBufferData(GL_ARRAY_BUFFER, sizeof(planeVerts), planeVerts, GL_STATIC_DRAW);
    glEnableVertexAttribArray(0);
    glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, 8 * sizeof(float), (void*)0);
    glEnableVertexAttribArray(1);
    glVertexAttribPointer(1, 3, GL_FLOAT, GL_FALSE, 8 * sizeof(float), (void*)(3 * sizeof(float)));
    glEnableVertexAttribArray(2);
    glVertexAttribPointer(2, 2, GL_FLOAT, GL_FALSE, 8 * sizeof(float), (void*)(6 * sizeof(float)));

    std::vector<float> cVerts;
    std::vector<unsigned int> cIdx;
    const unsigned int SEGS = 24;
    for (unsigned int i = 0; i <= SEGS; ++i) {
        float u = static_cast<float>(i) / SEGS;
        float a = u * 2.0f * PI;
        float cx = std::cos(a), cz = std::sin(a);
        cVerts.insert(cVerts.end(), { cx * 0.5f,  0.5f, cz * 0.5f, cx, 0.0f, cz, u, 1.0f });
        cVerts.insert(cVerts.end(), { cx * 0.5f, -0.5f, cz * 0.5f, cx, 0.0f, cz, u, 0.0f });
    }
    for (unsigned int i = 0; i < SEGS; ++i) {
        unsigned int t0 = i * 2, b0 = i * 2 + 1, t1 = (i + 1) * 2, b1 = (i + 1) * 2 + 1;
        cIdx.push_back(t0); cIdx.push_back(t1); cIdx.push_back(b0);
        cIdx.push_back(b0); cIdx.push_back(t1); cIdx.push_back(b1);
    }
    unsigned int topCenter = static_cast<unsigned int>(cVerts.size() / 8);
    cVerts.insert(cVerts.end(), { 0.0f, 0.5f, 0.0f, 0.0f, 1.0f, 0.0f, 0.5f, 0.5f });
    unsigned int botCenter = static_cast<unsigned int>(cVerts.size() / 8);
    cVerts.insert(cVerts.end(), { 0.0f, -0.5f, 0.0f, 0.0f, -1.0f, 0.0f, 0.5f, 0.5f });
    for (unsigned int i = 0; i < SEGS; ++i) {
        float a0 = (static_cast<float>(i) / SEGS) * 2.0f * PI;
        float a1 = (static_cast<float>(i + 1) / SEGS) * 2.0f * PI;
        unsigned int vt0 = static_cast<unsigned int>(cVerts.size() / 8);
        cVerts.insert(cVerts.end(), { std::cos(a0) * 0.5f, 0.5f, std::sin(a0) * 0.5f, 0.0f, 1.0f, 0.0f, 0.5f + std::cos(a0) * 0.5f, 0.5f + std::sin(a0) * 0.5f });
        unsigned int vt1 = static_cast<unsigned int>(cVerts.size() / 8);
        cVerts.insert(cVerts.end(), { std::cos(a1) * 0.5f, 0.5f, std::sin(a1) * 0.5f, 0.0f, 1.0f, 0.0f, 0.5f + std::cos(a1) * 0.5f, 0.5f + std::sin(a1) * 0.5f });
        cIdx.push_back(topCenter); cIdx.push_back(vt1); cIdx.push_back(vt0);

        unsigned int vb0 = static_cast<unsigned int>(cVerts.size() / 8);
        cVerts.insert(cVerts.end(), { std::cos(a0) * 0.5f, -0.5f, std::sin(a0) * 0.5f, 0.0f, -1.0f, 0.0f, 0.5f + std::cos(a0) * 0.5f, 0.5f + std::sin(a0) * 0.5f });
        unsigned int vb1 = static_cast<unsigned int>(cVerts.size() / 8);
        cVerts.insert(cVerts.end(), { std::cos(a1) * 0.5f, -0.5f, std::sin(a1) * 0.5f, 0.0f, -1.0f, 0.0f, 0.5f + std::cos(a1) * 0.5f, 0.5f + std::sin(a1) * 0.5f });
        cIdx.push_back(botCenter); cIdx.push_back(vb0); cIdx.push_back(vb1);
    }
    cylIndexCount = static_cast<unsigned int>(cIdx.size());
    glGenVertexArrays(1, &cylVAO);
    glGenBuffers(1, &cylVBO);
    glGenBuffers(1, &cylEBO);
    glBindVertexArray(cylVAO);
    glBindBuffer(GL_ARRAY_BUFFER, cylVBO);
    glBufferData(GL_ARRAY_BUFFER, cVerts.size() * sizeof(float), cVerts.data(), GL_STATIC_DRAW);
    glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, cylEBO);
    glBufferData(GL_ELEMENT_ARRAY_BUFFER, cIdx.size() * sizeof(unsigned int), cIdx.data(), GL_STATIC_DRAW);
    glEnableVertexAttribArray(0);
    glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, 8 * sizeof(float), (void*)0);
    glEnableVertexAttribArray(1);
    glVertexAttribPointer(1, 3, GL_FLOAT, GL_FALSE, 8 * sizeof(float), (void*)(3 * sizeof(float)));
    glEnableVertexAttribArray(2);
    glVertexAttribPointer(2, 2, GL_FLOAT, GL_FALSE, 8 * sizeof(float), (void*)(6 * sizeof(float)));

    float skyVerts[] = {
        -1,  1, -1, -1, -1, -1,  1, -1, -1,  1, -1, -1,  1,  1, -1, -1,  1, -1,
        -1, -1,  1, -1, -1, -1, -1,  1, -1, -1,  1, -1, -1,  1,  1, -1, -1,  1,
         1, -1, -1,  1, -1,  1,  1,  1,  1,  1,  1,  1,  1,  1, -1,  1, -1, -1,
        -1, -1,  1, -1,  1,  1,  1,  1,  1,  1,  1,  1,  1, -1,  1, -1, -1,  1,
        -1,  1, -1,  1,  1, -1,  1,  1,  1,  1,  1,  1, -1,  1,  1, -1,  1, -1,
        -1, -1, -1, -1, -1,  1,  1, -1, -1,  1, -1, -1, -1, -1,  1,  1, -1,  1
    };
    glGenVertexArrays(1, &skyboxVAO);
    glGenBuffers(1, &skyboxVBO);
    glBindVertexArray(skyboxVAO);
    glBindBuffer(GL_ARRAY_BUFFER, skyboxVBO);
    glBufferData(GL_ARRAY_BUFFER, sizeof(skyVerts), skyVerts, GL_STATIC_DRAW);
    glEnableVertexAttribArray(0);
    glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, 3 * sizeof(float), (void*)0);

    float quadVerts[] = {
        -1.0f,  1.0f,  0.0f, 1.0f,
        -1.0f, -1.0f,  0.0f, 0.0f,
         1.0f, -1.0f,  1.0f, 0.0f,
        -1.0f,  1.0f,  0.0f, 1.0f,
         1.0f, -1.0f,  1.0f, 0.0f,
         1.0f,  1.0f,  1.0f, 1.0f
    };
    glGenVertexArrays(1, &quadVAO);
    glGenBuffers(1, &quadVBO);
    glBindVertexArray(quadVAO);
    glBindBuffer(GL_ARRAY_BUFFER, quadVBO);
    glBufferData(GL_ARRAY_BUFFER, sizeof(quadVerts), quadVerts, GL_STATIC_DRAW);
    glEnableVertexAttribArray(0);
    glVertexAttribPointer(0, 2, GL_FLOAT, GL_FALSE, 4 * sizeof(float), (void*)0);
    glEnableVertexAttribArray(1);
    glVertexAttribPointer(1, 2, GL_FLOAT, GL_FALSE, 4 * sizeof(float), (void*)(2 * sizeof(float)));

    // 1) Move Gizmo (3 axes + arrows)
    float moveVerts[] = {
        0,0,0, 0.95f,0.25f,0.25f,  1,0,0, 0.95f,0.25f,0.25f,
        1,0,0, 0.95f,0.25f,0.25f,  0.85f, 0.07f,0, 0.95f,0.25f,0.25f,
        1,0,0, 0.95f,0.25f,0.25f,  0.85f,-0.07f,0, 0.95f,0.25f,0.25f,
        0,0,0, 0.25f,0.90f,0.35f,  0,1,0, 0.25f,0.90f,0.35f,
        0,1,0, 0.25f,0.90f,0.35f,  0.07f,0.85f,0, 0.25f,0.90f,0.35f,
        0,1,0, 0.25f,0.90f,0.35f, -0.07f,0.85f,0, 0.25f,0.90f,0.35f,
        0,0,0, 0.25f,0.55f,0.98f,  0,0,1, 0.25f,0.55f,0.98f,
        0,0,1, 0.25f,0.55f,0.98f,  0, 0.07f,0.85f, 0.25f,0.55f,0.98f,
        0,0,1, 0.25f,0.55f,0.98f,  0,-0.07f,0.85f, 0.25f,0.55f,0.98f,
    };
    glGenVertexArrays(1, &gizmoMoveVAO);
    glGenBuffers(1, &gizmoMoveVBO);
    glBindVertexArray(gizmoMoveVAO);
    glBindBuffer(GL_ARRAY_BUFFER, gizmoMoveVBO);
    glBufferData(GL_ARRAY_BUFFER, sizeof(moveVerts), moveVerts, GL_STATIC_DRAW);
    glEnableVertexAttribArray(0);
    glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, 6 * sizeof(float), (void*)0);
    glEnableVertexAttribArray(1);
    glVertexAttribPointer(1, 3, GL_FLOAT, GL_FALSE, 6 * sizeof(float), (void*)(3 * sizeof(float)));

    // 2) Rotate Gizmo (3 orthogonal circles: X=YZ, Y=XZ, Z=XY)
    std::vector<float> rotVerts;
    const int RING_SEGS = 48;
    for (int i = 0; i < RING_SEGS; ++i) {
        float a0 = (static_cast<float>(i) / RING_SEGS) * 2.0f * PI;
        float a1 = (static_cast<float>(i + 1) / RING_SEGS) * 2.0f * PI;
        // X-axis ring (YZ)
        rotVerts.insert(rotVerts.end(), { 0, std::cos(a0)*0.85f, std::sin(a0)*0.85f, 0.95f,0.25f,0.25f, 0, std::cos(a1)*0.85f, std::sin(a1)*0.85f, 0.95f,0.25f,0.25f });
        // Y-axis ring (XZ)
        rotVerts.insert(rotVerts.end(), { std::cos(a0)*0.85f, 0, std::sin(a0)*0.85f, 0.25f,0.90f,0.35f, std::cos(a1)*0.85f, 0, std::sin(a1)*0.85f, 0.25f,0.90f,0.35f });
        // Z-axis ring (XY)
        rotVerts.insert(rotVerts.end(), { std::cos(a0)*0.85f, std::sin(a0)*0.85f, 0, 0.25f,0.55f,0.98f, std::cos(a1)*0.85f, std::sin(a1)*0.85f, 0, 0.25f,0.55f,0.98f });
    }
    gizmoRotateVertexCount = static_cast<unsigned int>(rotVerts.size() / 6);
    glGenVertexArrays(1, &gizmoRotateVAO);
    glGenBuffers(1, &gizmoRotateVBO);
    glBindVertexArray(gizmoRotateVAO);
    glBindBuffer(GL_ARRAY_BUFFER, gizmoRotateVBO);
    glBufferData(GL_ARRAY_BUFFER, rotVerts.size() * sizeof(float), rotVerts.data(), GL_STATIC_DRAW);
    glEnableVertexAttribArray(0);
    glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, 6 * sizeof(float), (void*)0);
    glEnableVertexAttribArray(1);
    glVertexAttribPointer(1, 3, GL_FLOAT, GL_FALSE, 6 * sizeof(float), (void*)(3 * sizeof(float)));

    // 3) Scale Gizmo (3 axes + cube handles at tips)
    std::vector<float> scaleVerts;
    auto pushLine = [&](float x0, float y0, float z0, float x1, float y1, float z1, float r, float g, float b) {
        scaleVerts.insert(scaleVerts.end(), { x0,y0,z0,r,g,b, x1,y1,z1,r,g,b });
    };
    auto pushTipBox = [&](float cx, float cy, float cz, float r, float g, float b) {
        float h = 0.06f;
        pushLine(cx-h,cy-h,cz-h, cx+h,cy-h,cz-h, r,g,b); pushLine(cx+h,cy-h,cz-h, cx+h,cy+h,cz-h, r,g,b);
        pushLine(cx+h,cy+h,cz-h, cx-h,cy+h,cz-h, r,g,b); pushLine(cx-h,cy+h,cz-h, cx-h,cy-h,cz-h, r,g,b);
        pushLine(cx-h,cy-h,cz+h, cx+h,cy-h,cz+h, r,g,b); pushLine(cx+h,cy-h,cz+h, cx+h,cy+h,cz+h, r,g,b);
        pushLine(cx+h,cy+h,cz+h, cx-h,cy+h,cz+h, r,g,b); pushLine(cx-h,cy+h,cz+h, cx-h,cy-h,cz+h, r,g,b);
        pushLine(cx-h,cy-h,cz-h, cx-h,cy-h,cz+h, r,g,b); pushLine(cx+h,cy-h,cz-h, cx+h,cy-h,cz+h, r,g,b);
        pushLine(cx+h,cy+h,cz-h, cx+h,cy+h,cz+h, r,g,b); pushLine(cx-h,cy+h,cz-h, cx-h,cy+h,cz+h, r,g,b);
    };
    pushLine(0,0,0, 1,0,0, 0.95f,0.25f,0.25f); pushTipBox(1,0,0, 0.95f,0.25f,0.25f);
    pushLine(0,0,0, 0,1,0, 0.25f,0.90f,0.35f); pushTipBox(0,1,0, 0.25f,0.90f,0.35f);
    pushLine(0,0,0, 0,0,1, 0.25f,0.55f,0.98f); pushTipBox(0,0,1, 0.25f,0.55f,0.98f);
    gizmoScaleVertexCount = static_cast<unsigned int>(scaleVerts.size() / 6);
    glGenVertexArrays(1, &gizmoScaleVAO);
    glGenBuffers(1, &gizmoScaleVBO);
    glBindVertexArray(gizmoScaleVAO);
    glBindBuffer(GL_ARRAY_BUFFER, gizmoScaleVBO);
    glBufferData(GL_ARRAY_BUFFER, scaleVerts.size() * sizeof(float), scaleVerts.data(), GL_STATIC_DRAW);
    glEnableVertexAttribArray(0);
    glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, 6 * sizeof(float), (void*)0);
    glEnableVertexAttribArray(1);
    glVertexAttribPointer(1, 3, GL_FLOAT, GL_FALSE, 6 * sizeof(float), (void*)(3 * sizeof(float)));

    // 4) Camera Viewport Gizmo (cyan wireframe box + frustum pyramid toward -Z)
    std::vector<float> camVerts;
    auto pushCamLine = [&](float x0, float y0, float z0, float x1, float y1, float z1) {
        camVerts.insert(camVerts.end(), { x0,y0,z0, 0.28f,0.85f,0.98f, x1,y1,z1, 0.28f,0.85f,0.98f });
    };
    float cw = 0.22f, ch = 0.16f, cz = 0.20f;
    pushCamLine(-cw,-ch,-cz, cw,-ch,-cz); pushCamLine(cw,-ch,-cz, cw,ch,-cz);
    pushCamLine(cw,ch,-cz, -cw,ch,-cz);  pushCamLine(-cw,ch,-cz, -cw,-ch,-cz);
    pushCamLine(-cw,-ch,cz, cw,-ch,cz);   pushCamLine(cw,-ch,cz, cw,ch,cz);
    pushCamLine(cw,ch,cz, -cw,ch,cz);    pushCamLine(-cw,ch,cz, -cw,-ch,cz);
    pushCamLine(-cw,-ch,-cz, -cw,-ch,cz); pushCamLine(cw,-ch,-cz, cw,-ch,cz);
    pushCamLine(cw,ch,-cz, cw,ch,cz);     pushCamLine(-cw,ch,-cz, -cw,ch,cz);
    float fw = 0.45f, fh = 0.30f, fz = -0.85f;
    pushCamLine(0,0,-cz, -fw,-fh,fz); pushCamLine(0,0,-cz, fw,-fh,fz);
    pushCamLine(0,0,-cz, fw,fh,fz);   pushCamLine(0,0,-cz, -fw,fh,fz);
    pushCamLine(-fw,-fh,fz, fw,-fh,fz); pushCamLine(fw,-fh,fz, fw,fh,fz);
    pushCamLine(fw,fh,fz, -fw,fh,fz);   pushCamLine(-fw,fh,fz, -fw,-fh,fz);
    gizmoCamVertexCount = static_cast<unsigned int>(camVerts.size() / 6);
    glGenVertexArrays(1, &gizmoCamVAO);
    glGenBuffers(1, &gizmoCamVBO);
    glBindVertexArray(gizmoCamVAO);
    glBindBuffer(GL_ARRAY_BUFFER, gizmoCamVBO);
    glBufferData(GL_ARRAY_BUFFER, camVerts.size() * sizeof(float), camVerts.data(), GL_STATIC_DRAW);
    glEnableVertexAttribArray(0);
    glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, 6 * sizeof(float), (void*)0);
    glEnableVertexAttribArray(1);
    glVertexAttribPointer(1, 3, GL_FLOAT, GL_FALSE, 6 * sizeof(float), (void*)(3 * sizeof(float)));

    // 5) Light Viewport Gizmo (amber octahedron + rays)
    std::vector<float> lightVerts;
    auto pushLightLine = [&](float x0, float y0, float z0, float x1, float y1, float z1) {
        lightVerts.insert(lightVerts.end(), { x0,y0,z0, 1.0f,0.82f,0.28f, x1,y1,z1, 1.0f,0.82f,0.28f });
    };
    float d = 0.25f, ray = 0.42f;
    pushLightLine(0,d,0, d,0,0);  pushLightLine(0,d,0, -d,0,0);
    pushLightLine(0,d,0, 0,0,d);  pushLightLine(0,d,0, 0,0,-d);
    pushLightLine(0,-d,0, d,0,0); pushLightLine(0,-d,0, -d,0,0);
    pushLightLine(0,-d,0, 0,0,d); pushLightLine(0,-d,0, 0,0,-d);
    pushLightLine(d,0,0, 0,0,d);  pushLightLine(0,0,d, -d,0,0);
    pushLightLine(-d,0,0, 0,0,-d); pushLightLine(0,0,-d, d,0,0);
    pushLightLine(-ray,0,0, ray,0,0); pushLightLine(0,-ray,0, 0,ray,0); pushLightLine(0,0,-ray, 0,0,ray);
    gizmoLightVertexCount = static_cast<unsigned int>(lightVerts.size() / 6);
    glGenVertexArrays(1, &gizmoLightVAO);
    glGenBuffers(1, &gizmoLightVBO);
    glBindVertexArray(gizmoLightVAO);
    glBindBuffer(GL_ARRAY_BUFFER, gizmoLightVBO);
    glBufferData(GL_ARRAY_BUFFER, lightVerts.size() * sizeof(float), lightVerts.data(), GL_STATIC_DRAW);
    glEnableVertexAttribArray(0);
    glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, 6 * sizeof(float), (void*)0);
    glEnableVertexAttribArray(1);
    glVertexAttribPointer(1, 3, GL_FLOAT, GL_FALSE, 6 * sizeof(float), (void*)(3 * sizeof(float)));

    glBindVertexArray(0);
}

void RenderSystem::destroyGeometry() {
    if (cubeVAO) { glDeleteVertexArrays(1, &cubeVAO); cubeVAO = 0; }
    if (cubeVBO) { glDeleteBuffers(1, &cubeVBO); cubeVBO = 0; }
    if (sphereVAO) { glDeleteVertexArrays(1, &sphereVAO); sphereVAO = 0; }
    if (sphereVBO) { glDeleteBuffers(1, &sphereVBO); sphereVBO = 0; }
    if (sphereEBO) { glDeleteBuffers(1, &sphereEBO); sphereEBO = 0; }
    if (planeVAO) { glDeleteVertexArrays(1, &planeVAO); planeVAO = 0; }
    if (planeVBO) { glDeleteBuffers(1, &planeVBO); planeVBO = 0; }
    if (cylVAO) { glDeleteVertexArrays(1, &cylVAO); cylVAO = 0; }
    if (cylVBO) { glDeleteBuffers(1, &cylVBO); cylVBO = 0; }
    if (cylEBO) { glDeleteBuffers(1, &cylEBO); cylEBO = 0; }
    if (skyboxVAO) { glDeleteVertexArrays(1, &skyboxVAO); skyboxVAO = 0; }
    if (skyboxVBO) { glDeleteBuffers(1, &skyboxVBO); skyboxVBO = 0; }
    if (quadVAO) { glDeleteVertexArrays(1, &quadVAO); quadVAO = 0; }
    if (quadVBO) { glDeleteBuffers(1, &quadVBO); quadVBO = 0; }
    if (gizmoMoveVAO) { glDeleteVertexArrays(1, &gizmoMoveVAO); gizmoMoveVAO = 0; }
    if (gizmoMoveVBO) { glDeleteBuffers(1, &gizmoMoveVBO); gizmoMoveVBO = 0; }
    if (gizmoRotateVAO) { glDeleteVertexArrays(1, &gizmoRotateVAO); gizmoRotateVAO = 0; }
    if (gizmoRotateVBO) { glDeleteBuffers(1, &gizmoRotateVBO); gizmoRotateVBO = 0; }
    if (gizmoScaleVAO) { glDeleteVertexArrays(1, &gizmoScaleVAO); gizmoScaleVAO = 0; }
    if (gizmoScaleVBO) { glDeleteBuffers(1, &gizmoScaleVBO); gizmoScaleVBO = 0; }
    if (gizmoCamVAO) { glDeleteVertexArrays(1, &gizmoCamVAO); gizmoCamVAO = 0; }
    if (gizmoCamVBO) { glDeleteBuffers(1, &gizmoCamVBO); gizmoCamVBO = 0; }
    if (gizmoLightVAO) { glDeleteVertexArrays(1, &gizmoLightVAO); gizmoLightVAO = 0; }
    if (gizmoLightVBO) { glDeleteBuffers(1, &gizmoLightVBO); gizmoLightVBO = 0; }
    if (wireBoxVAO) { glDeleteVertexArrays(1, &wireBoxVAO); wireBoxVAO = 0; }
    if (wireBoxVBO) { glDeleteBuffers(1, &wireBoxVBO); wireBoxVBO = 0; }
}

} // namespace Flux
