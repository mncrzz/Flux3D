#pragma once

#include <glm/glm.hpp>
#include <glm/gtc/matrix_transform.hpp>
#include <glm/gtc/quaternion.hpp>
#include <btBulletDynamicsCommon.h>
#include <BulletSoftBody/btSoftRigidDynamicsWorld.h>
#include <BulletSoftBody/btSoftBodyRigidBodyCollisionConfiguration.h>
#include <BulletSoftBody/btSoftBodyHelpers.h>
#include <string>
#include <vector>
#include <memory>
#include <functional>
#include <unordered_map>
#include <map>
#include <cstdint>

namespace Flux {

struct ModelAsset;
class AudioEngine;
class PieceLibrary;

struct DecalInstance {
    int owner = 0;
    glm::vec3 position = glm::vec3(0.0f);
    glm::vec3 normal = glm::vec3(0.0f, 1.0f, 0.0f);
    glm::vec2 size = glm::vec2(0.4f, 0.4f);
    std::string texturePath;
    float lifetime = 25.0f;
    float maxLifetime = 25.0f;
    glm::vec4 color = glm::vec4(1.0f);
};

enum class ObjectShape {
    Empty = 0,
    Box = 1,
    Sphere = 2,
    Plane = 3,
    Cylinder = 4,
    CustomModel = 5,
    SetPiece = 6
};

enum class ColliderShape {
    None = 0,
    Box = 1,
    Sphere = 2,
    Capsule = 3,
    Cylinder = 4,
    Plane = 5,
    Mesh = 6
};

enum class LightType {
    Point = 0,
    Directional = 1,
    Spot = 2
};

enum class JointType {
    None = 0,
    Point2Point = 1,
    Hinge = 2,
    ConeTwist = 3
};

enum class CameraEffectType {
    Vignette = 0,
    ChromaticAberration = 1,
    FilmGrain = 2,
    LensDistortion = 3,
    Bloom = 4,
    ColorGrading = 5,
    PixelateCRT = 6,
    Letterbox = 7,
    NightVision = 8,
    Sharpen = 9,
    RadialBlur = 10
};

enum class UIElementType {
    Panel = 0,
    Text = 1,
    Image = 2,
    Button = 3,
    ProgressBar = 4
};

enum class UIAnchor {
    TopLeft = 0,
    TopCenter = 1,
    TopRight = 2,
    MiddleLeft = 3,
    Center = 4,
    MiddleRight = 5,
    BottomLeft = 6,
    BottomCenter = 7,
    BottomRight = 8
};

enum class UITextAlign {
    Left = 0,
    Center = 1,
    Right = 2
};

enum class SoftBodyShape {
    JellyCube = 0,
    JellySphere = 1,
    Cloth = 2,
    Rope = 3
};

enum class ForceFieldType {
    DirectionalWind = 0,
    RadialAttract = 1,
    RadialRepel = 2,
    Vortex = 3
};

struct MeshComponent {
    bool enabled = true;
    ObjectShape shape = ObjectShape::Box;
    int part = 0; // Mesh library object ID
    bool libraryCollision = true;
    std::string materialOverride;
    std::string modelPath;
    std::string texturePath;
    std::string normalMapPath;
    std::string roughnessMapPath;
    std::string materialGraph;
    glm::vec2 uvTiling = glm::vec2(1.0f);
    glm::vec3 albedo = glm::vec3(0.42f, 0.44f, 0.48f);
    float roughness = 0.65f;
    float metallic = 0.25f;
    glm::vec3 emissionColor = glm::vec3(0.0f);
    float emissionStrength = 0.0f;
    bool castsShadow = true;
};

struct ColliderComponent {
    bool enabled = true;
    ColliderShape shape = ColliderShape::Box;
    glm::vec3 size = glm::vec3(1.0f);
    float radius = 0.5f;
    float height = 1.0f;
    glm::vec3 center = glm::vec3(0.0f);
    bool isTrigger = false;
    bool isConvex = false;
};

struct RigidbodyComponent {
    bool enabled = false;
    float mass = 1.0f;
    float friction = 0.5f;
    float restitution = 0.0f;
    float linearDamping = 0.05f;
    float angularDamping = 0.05f;
    float gravityScale = 1.f;
    bool continuous = true;
    bool isKinematic = false;
    bool freezeRotationX = false;
    bool freezeRotationY = false;
    bool freezeRotationZ = false;
    btRigidBody* rigidBody = nullptr;
};

using PhysicsComponent = RigidbodyComponent;

struct AudioSourceComponent {
    bool enabled = false;
    std::string clipPath;
    float volume = 1.0f;
    float pitch = 1.0f;
    bool loop = false;
    bool playOnStart = true;
    bool is3D = true;
    float minDistance = 1.0f;
    float maxDistance = 35.0f;
};

struct Particle {
    glm::vec3 position;
    glm::vec3 velocity;
    glm::vec4 color;
    float size;
    float lifetime;
    float maxLifetime;
};

struct ParticleSystemComponent {
    bool enabled = false;
    int maxParticles = 120;
    float emissionRate = 25.0f;
    float lifetime = 1.2f;
    glm::vec3 startColor = glm::vec3(1.0f, 0.6f, 0.15f);
    glm::vec3 endColor = glm::vec3(0.2f, 0.05f, 0.02f);
    float startSize = 0.3f;
    float endSize = 0.05f;
    glm::vec3 velocityMin = glm::vec3(-0.6f, 1.0f, -0.6f);
    glm::vec3 velocityMax = glm::vec3(0.6f, 2.5f, 0.6f);
    float gravity = -0.6f;
    bool loop = true;
    std::string texturePath;

    // Runtime state
    std::vector<Particle> particles;
    float emitTimer = 0.0f;
};

struct ScriptComponent {
    bool enabled = false;
    std::string scriptPath;
    bool started = false;
};

struct CameraEffect {
    CameraEffectType type = CameraEffectType::Vignette;
    bool enabled = true;
    float intensity = 0.35f;
    float param1 = 1.0f;
    float param2 = 1.0f;
    glm::vec3 color = glm::vec3(1.0f);
};

struct CameraComponent {
    bool enabled = false;
    bool isMainCamera = true;
    bool orthographic = false;
    float orthoSize = 10.0f;
    float fov = 60.0f;
    float nearPlane = 0.1f;
    float farPlane = 250.0f;
    float mouseSensitivity = 0.12f;
    float roll = 0.0f;
    float smoothFollow = 0.0f;
    float shakeIntensity = 0.0f;
    float shakeDecay = 3.0f;
    bool previewInEditor = true;
    std::vector<CameraEffect> effects;
};

struct CharacterControllerComponent {
    bool enabled = false;
    float moveSpeed = 6.0f;
    float jumpForce = 6.5f;
    float gravity = 18.0f;
    float height = 1.8f;
    float radius = 0.35f;
    bool isGrounded = false;
    float slopeLimit=48.f,stepHeight=.29f,groundGrace=.08f,jumpBuffer=.11f;
    float graceTime=0,jumpTime=0,previousFallSpeed=0;
    glm::vec3 velocity = glm::vec3(0.0f);
    btRigidBody* capsuleBody = nullptr;

    // Right Mouse Button Physics Grab & Sandbox Tools
    bool canGrab = true;
    float grabRange = 5.0f;
    float grabDistance = 2.4f;
    float throwForce = 14.0f;
    bool physicsToolsEnabled = true;
    int grabbedObjectId = 0;
    int grabbedSoftNode = -1;
    float currentGrabDist = 2.4f;
    bool prevRmbDown = false;
    bool prevLmbDown = false;
    float stepCycle = 0.0f;
    bool wasGrounded = true;
};

struct JointComponent {
    bool enabled = false;
    JointType type = JointType::ConeTwist;
    int connectedObjectId = 0;
    glm::vec3 anchor = glm::vec3(0.0f);
    glm::vec3 connectedAnchor = glm::vec3(0.0f);
    glm::vec3 axis = glm::vec3(1.0f, 0.0f, 0.0f);
    float limitLow = -0.5f;
    float limitHigh = 0.5f;
    float twistLimit = 0.35f;
    bool disableCollision = true;
    btTypedConstraint* btConstraint = nullptr;
};

struct UIElementComponent {
    bool enabled = false;
    UIElementType type = UIElementType::Text;
    UIAnchor anchor = UIAnchor::TopLeft;
    UITextAlign textAlign = UITextAlign::Center;
    glm::vec2 pos = glm::vec2(30.0f, 30.0f);
    glm::vec2 size = glm::vec2(220.0f, 44.0f);
    bool visible = true;
    std::string text = "UI Text";
    std::string texturePath;
    float fontSize = 24.0f;
    glm::vec4 bgColor = glm::vec4(0.12f, 0.14f, 0.18f, 0.78f);
    glm::vec4 textColor = glm::vec4(1.0f, 1.0f, 1.0f, 1.0f);
    glm::vec4 fillColor = glm::vec4(0.24f, 0.68f, 0.96f, 0.95f);
    glm::vec4 borderColor = glm::vec4(1.0f, 1.0f, 1.0f, 0.25f);
    float borderWidth = 1.0f;
    float cornerRadius = 6.0f;
    float value = 0.75f; // For ProgressBar [0..1]
    int zOrder = 0;
    bool hovered = false;
    bool clicked = false;
};

struct SoftRenderVert {
    glm::vec3 pos;
    glm::vec3 normal;
    glm::vec2 uv;
};

struct SoftRenderTriRef {
    int n0 = 0;
    int n1 = 0;
    int n2 = 0;
    glm::vec2 uv0 = glm::vec2(0.0f);
    glm::vec2 uv1 = glm::vec2(0.0f);
    glm::vec2 uv2 = glm::vec2(0.0f);
};

struct SoftBodyComponent {
    bool enabled = false;
    SoftBodyShape shape = SoftBodyShape::JellyCube;
    int resolution = 4;
    float mass = 8.0f;
    float stiffness = 0.42f;
    float poseMatch = 0.55f;
    float volumePreserve = 14.0f;
    float pressure = 0.0f;
    float damping = 0.015f;
    float friction = 0.45f;
    float opacity = 0.78f;
    float sssStrength = 0.95f;
    int pinMode = 0;
    bool selfCollision = false;

    // Runtime only
    btSoftBody* btSoft = nullptr;
    std::vector<SoftRenderTriRef> surfaceTris;
    std::vector<SoftRenderVert> renderVerts;
};

struct ForceFieldComponent {
    bool enabled = false;
    ForceFieldType type = ForceFieldType::Vortex;
    float strength = 18.0f;
    float radius = 10.0f;
    glm::vec3 direction = glm::vec3(1.0f, 0.35f, 0.0f);
    bool affectSoftBodies = true;
    bool affectRigidBodies = true;
    bool affectCharacter = false;
};

struct LightComponent {
    bool enabled = false;
    LightType type = LightType::Point;
    glm::vec3 color = glm::vec3(0.95f, 0.90f, 0.82f);
    float intensity = 4.0f;
    float range = 25.0f;
    float spotCutoffDeg = 32.0f;
};

struct SceneObject {
    int id = 0;
    int parentId = 0; // 0 = root
    std::string name = "GameObject";
    bool active = true;

    glm::vec3 position = glm::vec3(0.0f);
    glm::vec3 rotation = glm::vec3(0.0f);
    glm::vec3 scale = glm::vec3(1.0f);
    glm::vec3 physicsWorldPos = glm::vec3(0.0f);
    glm::mat4 physicsRotation = glm::mat4(1.0f);
    glm::vec3 physicsScale{1};
    glm::vec3 previousPosition{};
    glm::quat previousRotation{1.f,0.f,0.f,0.f};
    bool interpolate=false;
    bool usePhysicsRotation = false;

    MeshComponent mesh;
    ColliderComponent collider;
    RigidbodyComponent rigidbody;
    JointComponent joint;
    ScriptComponent script;
    CameraComponent camera;
    CharacterControllerComponent character;
    LightComponent light;
    AudioSourceComponent audio;
    ParticleSystemComponent particles;
    UIElementComponent ui;
    SoftBodyComponent softbody;
    ForceFieldComponent forceField;

    glm::mat4 getLocalMatrix() const {
        glm::mat4 m = glm::translate(glm::mat4(1.0f), position);
        glm::quat q = glm::quat(glm::radians(rotation));
        m *= glm::mat4_cast(q);
        return glm::scale(m, scale);
    }
};

struct CollisionEvent {
    int objectA = 0;
    int objectB = 0;
    enum Phase { Enter, Stay, Exit } phase=Enter;
    bool trigger=false;
    glm::vec3 point{},normal{};
    float impulse=0;
};

struct SimulationStats {
    int steps=0,bodies=0,sleeping=0,contacts=0,shapes=0;
    double droppedSeconds=0;
    float stepMs=0;
    uint64_t ticks=0;
};

enum class HitSurface { Masonry, Steel, Wood, Glass, Rubber, Target, Torso, Head, Limb };
struct RaycastHit {
    bool hit = false;
    int objectId = 0;
    glm::vec3 point = glm::vec3(0.0f);
    glm::vec3 normal = glm::vec3(0.0f);
    float distance = 0.0f;
    HitSurface surface = HitSurface::Masonry;
    int joint = -1;
};

struct WorldSnapshot {
    std::vector<SceneObject> objects;
    int nextId = 1;
    glm::vec3 gravity = glm::vec3(0.0f);
    glm::vec3 lightPos = glm::vec3(12.0f, 9.0f, -10.0f);
    glm::vec3 lightColor = glm::vec3(0.92f, 0.94f, 1.0f);
    float lightIntensity = 5.5f;
};

class World {
public:
    World() = default;
    ~World();

    bool initialize();
    void shutdown();
    void clearAllObjects();
    void resetDefaultSpaceScene();

    void stepPhysics(float dt);
    static constexpr double tickSeconds=1.0/120.0;
    const SimulationStats& physicsStats()const{return stats;}
    void setPieceLibrary(std::shared_ptr<const PieceLibrary> library);
    glm::mat4 getRenderMatrix(int id)const;
    void setObjectActive(SceneObject*,bool);
    void setObjectScale(SceneObject*,const glm::vec3&);
    void stepParticles(float dt);
    void syncFromPhysics();
    const std::vector<CollisionEvent>& getRecentCollisions() const { return recentCollisions; }

    RaycastHit raycast(const glm::vec3& origin, const glm::vec3& direction, float maxDistance = 1000.0f);
    bool findStandingPosition(glm::vec3 eye,float height,float radius,glm::vec3& center) const;

    WorldSnapshot captureSnapshot() const;
    void restoreSnapshot(const WorldSnapshot& snap);

    SceneObject* createObject(const std::string& name, ObjectShape shape = ObjectShape::Box,
                              const glm::vec3& pos = glm::vec3(0.0f),
                              const glm::vec3& scale = glm::vec3(1.0f),
                              int parentId = 0);
    SceneObject* duplicateObject(int id);
    std::vector<int> subtreeIds(int root)const;
    SceneObject* insertSubtree(std::vector<SceneObject> batch,int parent,bool preserveExternalJoints);
    void deleteObject(int id);
    void setParent(int childId, int newParentId);
    void reorderObject(int movedId, int targetId, bool insertAfter);
    bool isDescendant(int potentialChildId, int ancestorId) const;

    void enablePhysics(SceneObject& obj, float mass);
    void disablePhysics(SceneObject& obj);
    void rebuildPhysicsBody(SceneObject& obj);
    void enableCharacterController(SceneObject& obj);
    void disableCharacterController(SceneObject& obj);
    void stepCharacterControllers(float dt, const glm::vec3& wishDir, bool jumpPressed);
    void updateCharacterGrab(const glm::vec3& camPos, const glm::vec3& camFront, bool rmbDown, bool lmbDown, float scrollDelta, float dt);
    void releaseGrab();
    int getGrabbedObjectId() const;
    void clearDynamicObjects();

    SceneObject* spawnRagdoll(const glm::vec3& position);
    SceneObject* spawnJelly(const glm::vec3& position, bool sphere = false, float size = 1.6f);
    SceneObject* spawnCloth(const glm::vec3& position, bool trampoline = false);
    SceneObject* spawnRope(const glm::vec3& position, float length = 3.5f);
    void enableSoftBody(SceneObject& obj, SoftBodyShape sbShape = SoftBodyShape::JellyCube);
    void disableSoftBody(SceneObject& obj);
    void rebuildSoftBody(SceneObject& obj);
    void updateSoftBodyRenderMesh(SceneObject& obj);
    void explode(const glm::vec3& center, float radius = 8.0f, float force = 28.0f);
    void applyForceAt(const glm::vec3& worldPoint, const glm::vec3& force, float radius = 2.5f);
    void rebuildConstraints();
    void removeConstraintsForObject(int objectId);

    void setModelAssetProvider(std::function<const ModelAsset*(const std::string&)> provider) {
        modelProvider = provider;
    }

    SceneObject* findById(int id);
    const SceneObject* findById(int id) const;
    SceneObject* findByName(const std::string& name);

    bool isGloballyActive(int id) const;

    glm::mat4 getWorldMatrix(int id) const;
    glm::vec3 getWorldPosition(int id) const;
    glm::quat getWorldRotation(int id) const;
    glm::vec3 getWorldForward(int id) const;
    void updateDescendantsTransforms(int parentId, bool fromPhysics = false);

    void setObjectPosition(SceneObject* obj, const glm::vec3& pos);
    void setObjectRotation(SceneObject* obj, const glm::vec3& eulerDeg);
    void applyImpulse(SceneObject* obj, const glm::vec3& impulse);

    void setGravity(const glm::vec3& g);
    glm::vec3 getGravity() const { return gravity; }

    void setLightPos(const glm::vec3& p) { lightPos = p; }
    glm::vec3 getLightPos() const { return lightPos; }
    void setLightColor(const glm::vec3& c) { lightColor = c; }
    glm::vec3 getLightColor() const { return lightColor; }
    void setLightIntensity(float i) { lightIntensity = i; }
    float getLightIntensity() const { return lightIntensity; }

    void setAudioEngine(AudioEngine* audio) { audioEngineRef = audio; }
    AudioEngine* getAudioEngine() const { return audioEngineRef; }

    void spawnDecal(const glm::vec3& pos, const glm::vec3& normal, const glm::vec2& size = glm::vec2(0.4f),
                    const std::string& texturePath = "", float lifetime = 25.0f, const glm::vec4& color = glm::vec4(1.0f),
                    int owner = 0);
    const std::vector<DecalInstance>& getDecals() const { return decals; }
    void clearDecals() { decals.clear(); }
    void updateDecals(float dt);

    const std::vector<SceneObject>& getObjects() const { return objects; }
    std::vector<SceneObject>& getObjectsMutable() { return objects; }

    int getNextId() const { return nextId; }
    void setNextId(int id) { nextId = id; }
    void addLoadedObject(const SceneObject& obj);

private:
    std::unique_ptr<btSoftBodyRigidBodyCollisionConfiguration> collisionConfig;
    std::unique_ptr<btCollisionDispatcher> dispatcher;
    std::unique_ptr<btBroadphaseInterface> broadphase;
    std::unique_ptr<btSequentialImpulseConstraintSolver> solver;
    std::unique_ptr<btSoftRigidDynamicsWorld> dynamicsWorld;

    struct CollisionGeometry {
        std::unique_ptr<btTriangleIndexVertexArray> array;
        std::vector<std::unique_ptr<btCollisionShape>> shapes;
    };
    std::unordered_map<int,CollisionGeometry> geometry;
    std::shared_ptr<const PieceLibrary> pieceLibrary;
    bool automaticMesh(const SceneObject&) const;
    btCollisionShape* libraryShape(const SceneObject&,glm::vec3 scale,bool convex);
    std::vector<btTypedConstraint*> constraints;
    std::vector<SceneObject> objects;
    std::unordered_map<int, size_t> byId;
    std::unordered_map<int,std::vector<int>> children;
    void reindex();
    std::vector<CollisionEvent> recentCollisions;
    std::vector<DecalInstance> decals;
    AudioEngine* audioEngineRef = nullptr;
    std::function<const ModelAsset*(const std::string&)> modelProvider;
    int nextId = 1;
    double accumulator=0.;
    SimulationStats stats;
    bool restoring=false,jumpWasDown=false,queuedJump=false;
    glm::vec3 movement{0};
    std::map<std::pair<int,int>,CollisionEvent> pairs;
    void stepControllerTick(float);
    void collectContacts();
    void releaseBody(btRigidBody*&);
    void moveBody(SceneObject&,bool resetVelocity=false);
    glm::vec3 worldScale(int id)const;

    glm::vec3 gravity = glm::vec3(0.0f, 0.0f, 0.0f);
    glm::vec3 lightPos = glm::vec3(12.0f, 9.0f, -10.0f);
    glm::vec3 lightColor = glm::vec3(0.92f, 0.94f, 1.0f);
    float lightIntensity = 5.5f;

    btCollisionShape* createCollisionShape(const SceneObject& obj);
    void applyForceFields(float fixedStep);
    static void physicsPreTickCallback(btDynamicsWorld* world, btScalar timeStep);
};

} // namespace Flux
