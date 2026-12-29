#include "scene/World.h"
#include "renderer/RenderSystem.h"
#include "audio/AudioEngine.h"
#include <glm/gtc/quaternion.hpp>
#include <cmath>
#include <algorithm>
#include <set>
#include <unordered_set>
#include <cstdlib>

namespace Flux {

World::~World() {
    shutdown();
}

bool World::initialize() {
    collisionConfig = std::make_unique<btSoftBodyRigidBodyCollisionConfiguration>();
    dispatcher = std::make_unique<btCollisionDispatcher>(collisionConfig.get());
    broadphase = std::make_unique<btDbvtBroadphase>();
    solver = std::make_unique<btSequentialImpulseConstraintSolver>();
    dynamicsWorld = std::make_unique<btSoftRigidDynamicsWorld>(
        dispatcher.get(), broadphase.get(), solver.get(), collisionConfig.get()
    );
    dynamicsWorld->getWorldInfo().m_dispatcher = dispatcher.get();
    dynamicsWorld->getWorldInfo().m_broadphase = broadphase.get();
    dynamicsWorld->getWorldInfo().m_gravity = btVector3(gravity.x, gravity.y, gravity.z);
    dynamicsWorld->getWorldInfo().air_density = 1.2f;
    dynamicsWorld->getWorldInfo().water_density = 0.0f;
    dynamicsWorld->getWorldInfo().water_offset = 0.0f;
    dynamicsWorld->getWorldInfo().water_normal = btVector3(0.0f, 0.0f, 0.0f);
    dynamicsWorld->getWorldInfo().m_sparsesdf.Initialize();
    dynamicsWorld->getSolverInfo().m_numIterations = 24;
    dynamicsWorld->getSolverInfo().m_splitImpulse = 1;
    dynamicsWorld->getSolverInfo().m_splitImpulsePenetrationThreshold = -0.02f;
    dynamicsWorld->getSolverInfo().m_erp = 0.2f;
    dynamicsWorld->getSolverInfo().m_erp2 = 0.25f;
    dynamicsWorld->getSolverInfo().m_solverMode |= SOLVER_USE_2_FRICTION_DIRECTIONS | SOLVER_FRICTION_SEPARATE;
    dynamicsWorld->getDispatchInfo().m_useContinuous = true;
    dynamicsWorld->getDispatchInfo().m_allowedCcdPenetration = 0.01f;
    dynamicsWorld->setInternalTickCallback(&World::physicsPreTickCallback, this, true);
    setGravity(gravity);
    resetDefaultSpaceScene();
    return true;
}

void World::shutdown() {
    clearAllObjects();
    dynamicsWorld.reset();
    solver.reset();
    broadphase.reset();
    dispatcher.reset();
    collisionConfig.reset();
}

void World::clearAllObjects() {
    if (dynamicsWorld) {
        for (btTypedConstraint* c : constraints) {
            dynamicsWorld->removeConstraint(c);
            delete c;
        }
        constraints.clear();

        for (int i = dynamicsWorld->getNumCollisionObjects() - 1; i >= 0; --i) {
            btCollisionObject* obj = dynamicsWorld->getCollisionObjectArray()[i];
            if (btSoftBody* sb = btSoftBody::upcast(obj)) {
                dynamicsWorld->removeSoftBody(sb);
                delete sb;
            } else {
                btRigidBody* body = btRigidBody::upcast(obj);
                if (body && body->getMotionState()) {
                    delete body->getMotionState();
                }
                dynamicsWorld->removeCollisionObject(obj);
                delete obj;
            }
        }
        dynamicsWorld->getWorldInfo().m_sparsesdf.Reset();
    }
    geometry.clear();pieceLibrary.reset();children.clear();pairs.clear();decals.clear();
    jumpWasDown=queuedJump=false;movement={};stats={};accumulator=0;
    objects.clear();
    byId.clear();
    recentCollisions.clear();
    nextId = 1;
}

WorldSnapshot World::captureSnapshot() const {
    WorldSnapshot snap;
    snap.nextId = nextId;
    snap.gravity = gravity;
    snap.lightPos = lightPos;
    snap.lightColor = lightColor;
    snap.lightIntensity = lightIntensity;
    snap.objects = objects;
    for (auto& o : snap.objects) {
        o.rigidbody.rigidBody = nullptr;
        o.character.capsuleBody = nullptr;
        o.joint.btConstraint = nullptr;
        o.softbody.btSoft = nullptr;
        o.softbody.surfaceTris.clear();
        o.softbody.renderVerts.clear();
        o.usePhysicsRotation = false;
        o.script.started = false;
        o.particles.particles.clear();
        o.character.grabbedObjectId = 0;
        o.character.grabbedSoftNode = -1;
        o.ui.hovered = false;
        o.ui.clicked = false;
    }
    return snap;
}

void World::restoreSnapshot(const WorldSnapshot& snap) {
    clearAllObjects();
    nextId = snap.nextId;
    setGravity(snap.gravity);
    lightPos = snap.lightPos;
    lightColor = snap.lightColor;
    lightIntensity = snap.lightIntensity;
    restoring=true;
    objects.reserve(snap.objects.size());byId.reserve(snap.objects.size());
    for(const auto& obj:snap.objects)addLoadedObject(obj);
    // Serialized order is a UI preference: index all parents before deriving any collider.
    for(auto& obj:objects)if(obj.softbody.enabled || obj.character.enabled || obj.collider.enabled)rebuildPhysicsBody(obj);
    restoring=false;
    rebuildConstraints();
}

void World::resetDefaultSpaceScene() {
    clearAllObjects();

    auto* station = createObject("Orbital_Station", ObjectShape::Empty, glm::vec3(0.0f), glm::vec3(1.0f), 0);
    int stationId = station->id;

    auto* core = createObject("Station_Core", ObjectShape::Box, glm::vec3(0.0f, 0.0f, 0.0f), glm::vec3(2.4f, 6.0f, 2.4f), stationId);
    core->mesh.albedo = glm::vec3(0.28f, 0.30f, 0.34f);
    core->mesh.metallic = 0.75f;
    core->mesh.roughness = 0.38f;
    rebuildPhysicsBody(*core);

    auto* wingL = createObject("Station_Wing_L", ObjectShape::Box, glm::vec3(-3.8f, 0.8f, 0.0f), glm::vec3(4.2f, 0.35f, 1.6f), stationId);
    wingL->mesh.albedo = glm::vec3(0.20f, 0.23f, 0.28f);
    wingL->mesh.metallic = 0.6f;
    wingL->mesh.roughness = 0.45f;
    rebuildPhysicsBody(*wingL);

    auto* wingR = createObject("Station_Wing_R", ObjectShape::Box, glm::vec3(3.8f, -0.8f, 0.0f), glm::vec3(4.2f, 0.35f, 1.6f), stationId);
    wingR->mesh.albedo = glm::vec3(0.20f, 0.23f, 0.28f);
    wingR->mesh.metallic = 0.6f;
    wingR->mesh.roughness = 0.45f;
    rebuildPhysicsBody(*wingR);

    auto* dish = createObject("Station_Dish", ObjectShape::Cylinder, glm::vec3(0.0f, 3.6f, 0.0f), glm::vec3(1.4f, 0.4f, 1.4f), stationId);
    dish->mesh.albedo = glm::vec3(0.45f, 0.48f, 0.52f);
    dish->mesh.metallic = 0.85f;
    dish->mesh.roughness = 0.25f;
    rebuildPhysicsBody(*dish);

    auto* moon = createObject("Moon_01", ObjectShape::Sphere, glm::vec3(-7.0f, 3.5f, -5.5f), glm::vec3(3.6f), 0);
    moon->mesh.albedo = glm::vec3(0.44f, 0.42f, 0.40f);
    moon->mesh.metallic = 0.05f;
    moon->mesh.roughness = 0.88f;
    rebuildPhysicsBody(*moon);

    auto* belt = createObject("Asteroid_Belt", ObjectShape::Empty, glm::vec3(0.0f), glm::vec3(1.0f), 0);
    int beltId = belt->id;

    for (int i = 0; i < 12; ++i) {
        float angle = (static_cast<float>(i) / 12.0f) * 6.283185f;
        float radius = 7.5f + (i % 3) * 1.4f;
        float y = std::sin(angle * 2.0f) * 1.4f;
        float sz = 0.55f + (i % 4) * 0.22f;
        ObjectShape shp = (i % 2 == 0) ? ObjectShape::Box : ObjectShape::Sphere;
        auto* ast = createObject("Asteroid_" + std::to_string(i + 1), shp,
            glm::vec3(std::cos(angle) * radius, y, std::sin(angle) * radius), glm::vec3(sz), beltId);
        ast->mesh.albedo = (i % 2 == 0) ? glm::vec3(0.34f, 0.33f, 0.32f) : glm::vec3(0.38f, 0.36f, 0.34f);
        ast->mesh.roughness = 0.85f;
        ast->mesh.metallic = 0.1f;
        enablePhysics(*ast, 1.5f);
    }
}

btCollisionShape* World::createCollisionShape(const SceneObject& obj) {
    btCollisionShape* cs = nullptr;
    const auto& c = obj.collider;
    auto& owner=geometry[obj.id];
    const auto signedSize=worldScale(obj.id);
    const auto scale=glm::max(glm::abs(signedSize),glm::vec3(.0001f));
    const auto effScale=glm::max(scale*glm::abs(c.size),glm::vec3(.001f));
    const auto radius=std::max(.001f,std::abs(c.radius));

    if(obj.mesh.shape==ObjectShape::SetPiece && (c.shape==ColliderShape::Mesh || automaticMesh(obj))){
        const bool dynamic=obj.rigidbody.enabled && (obj.rigidbody.mass>0 || obj.rigidbody.isKinematic);
        const auto size=c.enabled ? signedSize*glm::abs(c.size) : signedSize;
        cs=libraryShape(obj,size,dynamic || (c.enabled && c.isConvex));
        if(!cs){geometry.erase(obj.id);return nullptr;}
    }
    ColliderShape shapeToUse = c.shape;
    if(!cs && shapeToUse==ColliderShape::None){geometry.erase(obj.id);return nullptr;}

    if(!cs)switch (shapeToUse) {
        case ColliderShape::Sphere: {
            float r=std::max(.001f,radius*std::max({scale.x,scale.y,scale.z}));
            cs = new btSphereShape(r);
            break;
        }
        case ColliderShape::Capsule: {
            float r=std::max(.001f,radius*std::max(scale.x,scale.z));
            float h=std::max(.001f,c.height*scale.y);
            cs = new btCapsuleShape(r, h);
            break;
        }
        case ColliderShape::Cylinder: {
            float r=std::max(.001f,radius*std::max(scale.x,scale.z));
            cs = new btCylinderShape(btVector3(r,std::max(.001f,c.height*scale.y*.5f),r));
            break;
        }
        case ColliderShape::Plane: {
            auto* comp = new btCompoundShape();
            btBoxShape* plate = new btBoxShape(btVector3(effScale.x * 0.5f, 0.25f, effScale.z * 0.5f));
            owner.shapes.emplace_back(plate);
            btTransform local;
            local.setIdentity();
            local.setOrigin(btVector3(0.0f, -0.25f, 0.0f));
            comp->addChildShape(local, plate);
            cs = comp;
            break;
        }
        case ColliderShape::Mesh: {
            const ModelAsset* mdl = nullptr;
            if (modelProvider && !obj.mesh.modelPath.empty()) {
                mdl = modelProvider(obj.mesh.modelPath);
            }
            if (mdl && !mdl->rawMeshes.empty()) {
                bool isDynamic = (obj.rigidbody.enabled && obj.rigidbody.mass > 0.0f && !obj.rigidbody.isKinematic);
                if (isDynamic || c.isConvex) {
                    auto* hull = new btConvexHullShape();
                    for (const auto& rm : mdl->rawMeshes) {
                        for (const auto& v : rm.positions) {
                            hull->addPoint(btVector3(v.x * effScale.x,
                                                    v.y * effScale.y,
                                                    v.z * effScale.z),false);
                        }
                    }
                    if(hull->getNumPoints()>64)hull->optimizeConvexHull();
                    hull->setMargin(.004f);hull->recalcLocalAabb();
                    cs = hull;
                } else {
                    int totalIndices = 0;
                    int totalVerts = 0;
                    for (const auto& rm : mdl->rawMeshes) {
                        totalIndices += (int)rm.indices.size();
                        totalVerts += (int)rm.positions.size();
                    }
                    if (totalIndices > 0 && totalVerts > 0) {
                        auto* indexVertexArrays = new btTriangleIndexVertexArray();
                        for (const auto& rm : mdl->rawMeshes) {
                            if (rm.indices.empty() || rm.positions.empty()) continue;
                            btIndexedMesh part;
                            part.m_numTriangles = (int)rm.indices.size() / 3;
                            part.m_triangleIndexBase = (const unsigned char*)rm.indices.data();
                            part.m_triangleIndexStride = 3 * sizeof(unsigned int);
                            part.m_numVertices = (int)rm.positions.size();
                            part.m_vertexBase = (const unsigned char*)rm.positions.data();
                            part.m_vertexStride = sizeof(glm::vec3);
                            part.m_indexType = PHY_INTEGER;
                            part.m_vertexType = PHY_FLOAT;
                            indexVertexArrays->addIndexedMesh(part, PHY_INTEGER);
                        }
                        owner.array.reset(indexVertexArrays);
                        auto* bvhShape = new btBvhTriangleMeshShape(indexVertexArrays, true);
                        bvhShape->setLocalScaling(btVector3(effScale.x,
                                                            effScale.y,
                                                            effScale.z));
                        cs = bvhShape;
                    } else {
                        cs = new btBoxShape(btVector3(effScale.x * 0.5f, effScale.y * 0.5f, effScale.z * 0.5f));
                    }
                }
            } else {
                cs = new btBoxShape(btVector3(effScale.x * 0.5f, effScale.y * 0.5f, effScale.z * 0.5f));
            }
            break;
        }
        case ColliderShape::Box:
        default: {
            glm::vec3 halfExt(std::max(0.005f, std::abs(effScale.x) * 0.5f),
                              std::max(0.005f, std::abs(effScale.y) * 0.5f),
                              std::max(0.005f, std::abs(effScale.z) * 0.5f));
            cs = new btBoxShape(btVector3(halfExt.x, halfExt.y, halfExt.z));
            float minHalf = std::min({ halfExt.x, halfExt.y, halfExt.z });
            if (minHalf < 0.12f) {
                cs->setMargin(std::max(0.004f, minHalf * 0.35f));
            }
            break;
        }
    }

    if (cs) {
        if (c.enabled && glm::length(c.center) > 0.0001f) {
            auto* comp = new btCompoundShape();
            btTransform local;
            local.setIdentity();
            const auto offset=signedSize*c.center;
            local.setOrigin(btVector3(offset.x,offset.y,offset.z));
            comp->addChildShape(local, cs);
            owner.shapes.emplace_back(cs);
            cs = comp;
        }
        owner.shapes.emplace_back(cs);
    }
    return cs;
}

SceneObject* World::createObject(const std::string& name, ObjectShape shape, const glm::vec3& pos, const glm::vec3& scale, int parentId) {
    SceneObject obj;
    obj.id = nextId++;
    obj.parentId = parentId && findById(parentId)?parentId:0;
    obj.name = name;
    obj.position = pos;
    obj.scale = scale;
    obj.mesh.enabled = (shape != ObjectShape::Empty);
    obj.mesh.shape = shape;

    if (shape != ObjectShape::Empty && shape < ObjectShape::SetPiece) {
        obj.collider.enabled = true;
        switch (shape) {
            case ObjectShape::Sphere: obj.collider.shape = ColliderShape::Sphere; break;
            case ObjectShape::Plane: obj.collider.shape = ColliderShape::Plane; break;
            case ObjectShape::Cylinder: obj.collider.shape = ColliderShape::Cylinder; break;
            case ObjectShape::CustomModel: obj.collider.shape = ColliderShape::Mesh; break;
            case ObjectShape::Box:
            default: obj.collider.shape = ColliderShape::Box; break;
        }
    } else {
        obj.collider.enabled = false;
        obj.collider.shape = ColliderShape::None;
    }

    byId[obj.id] = objects.size();
    if(obj.parentId)children[obj.parentId].push_back(obj.id);
    objects.push_back(obj);
    rebuildPhysicsBody(objects.back());
    return &objects.back();
}

void World::addLoadedObject(const SceneObject& loaded) {
    SceneObject obj = loaded;
    if (obj.id >= nextId) nextId = obj.id + 1;
    obj.rigidbody.rigidBody = nullptr;
    obj.character.capsuleBody = nullptr;
    obj.joint.btConstraint = nullptr;
    obj.softbody.btSoft = nullptr;
    obj.softbody.surfaceTris.clear();
    obj.softbody.renderVerts.clear();
    obj.usePhysicsRotation=obj.interpolate=false;
    obj.script.started = false;
    obj.particles.particles.clear();
    obj.character.grabbedObjectId = 0;
    obj.character.grabbedSoftNode = -1;
    obj.ui.hovered = false;
    obj.ui.clicked = false;
    byId[obj.id] = objects.size();
    if(obj.parentId)children[obj.parentId].push_back(obj.id);
    objects.push_back(obj);
    if(!restoring)rebuildPhysicsBody(objects.back());
}

bool World::isDescendant(int potentialChildId, int ancestorId) const {
    int cur = potentialChildId;
    size_t guard=0;
    while(cur && guard++<objects.size()){
        if (cur == ancestorId) return true;
        const SceneObject* obj = findById(cur);
        if (!obj) break;
        cur = obj->parentId;
    }
    return false;
}

void World::reorderObject(int movedId, int targetId, bool insertAfter) {
    if (movedId == targetId) return;
    if (targetId != 0 && isDescendant(targetId, movedId)) return;

    auto itMoved = std::find_if(objects.begin(), objects.end(), [&](const SceneObject& o) { return o.id == movedId; });
    auto itTarget = std::find_if(objects.begin(), objects.end(), [&](const SceneObject& o) { return o.id == targetId; });
    if (itMoved == objects.end() || itTarget == objects.end()) return;

    int newParent = itTarget->parentId;
    if(itMoved->parentId!=newParent)setParent(movedId,newParent);
    SceneObject movedCopy = *itMoved;
    objects.erase(itMoved);

    auto newTargetIt = std::find_if(objects.begin(), objects.end(), [&](const SceneObject& o) { return o.id == targetId; });
    if (insertAfter && newTargetIt != objects.end()) ++newTargetIt;
    objects.insert(newTargetIt, movedCopy);
    reindex();
}

void World::enablePhysics(SceneObject& obj, float mass) {
    disableSoftBody(obj);
    if(obj.character.enabled)disableCharacterController(obj);
    if(!obj.collider.enabled || obj.collider.shape==ColliderShape::None){
        obj.collider.enabled=true;
        obj.collider.shape=obj.mesh.shape==ObjectShape::Sphere?ColliderShape::Sphere:
            obj.mesh.shape==ObjectShape::Cylinder?ColliderShape::Cylinder:
            (obj.mesh.shape==ObjectShape::CustomModel || obj.mesh.shape==ObjectShape::SetPiece)?ColliderShape::Mesh:ColliderShape::Box;
    }
    obj.rigidbody.enabled = true;
    obj.rigidbody.mass = mass;
    rebuildPhysicsBody(obj);
}

void World::disablePhysics(SceneObject& obj) {
    removeConstraintsForObject(obj.id);
    releaseBody(obj.rigidbody.rigidBody);
    obj.rigidbody.enabled=false;
    obj.usePhysicsRotation=obj.interpolate=false;
}

void World::rebuildPhysicsBody(SceneObject& obj) {
    if (obj.softbody.enabled) {
        rebuildSoftBody(obj);
        return;
    }
    if (obj.character.enabled) {
        enableCharacterController(obj);
        return;
    }

    removeConstraintsForObject(obj.id);
    releaseBody(obj.rigidbody.rigidBody);
    obj.usePhysicsRotation=obj.interpolate=false;
    if(!dynamicsWorld || ((!obj.collider.enabled || obj.collider.shape==ColliderShape::None) &&
       !automaticMesh(obj)) || !isGloballyActive(obj.id))return;
    obj.physicsScale=worldScale(obj.id);
    btCollisionShape* shape = createCollisionShape(obj);
    if (!shape) return;

    glm::vec3 worldPos = getWorldPosition(obj.id);
    glm::quat worldRot = getWorldRotation(obj.id);

    btTransform t;
    t.setIdentity();
    t.setOrigin(btVector3(worldPos.x, worldPos.y, worldPos.z));
    t.setRotation(btQuaternion(worldRot.x, worldRot.y, worldRot.z, worldRot.w));

    float mass = 0.0f;
    if (obj.rigidbody.enabled && !obj.rigidbody.isKinematic) {
        mass = std::clamp(obj.rigidbody.mass,0.f,1.e6f);
    }

    btVector3 inertia(0, 0, 0);
    if (mass > 0.0f) {
        shape->calculateLocalInertia(mass, inertia);
    }

    auto* motion = new btDefaultMotionState(t);
    btRigidBody::btRigidBodyConstructionInfo info(mass, motion, shape, inertia);
    auto* body = new btRigidBody(info);
    body->setUserIndex(obj.id);
    body->setDamping(std::clamp(obj.rigidbody.linearDamping,0.f,1.f),std::clamp(obj.rigidbody.angularDamping,0.f,1.f));
    float f=std::clamp(obj.rigidbody.friction,0.f,2.f);
    body->setFriction(std::sqrt(f));
    body->setRollingFriction(f*.015f);
    body->setSpinningFriction(f*.025f);
    body->setSleepingThresholds(.12f,.18f);
    body->setRestitution(std::clamp(obj.rigidbody.restitution, 0.0f, 1.0f));

    if (obj.rigidbody.enabled) {
        body->setAngularFactor(btVector3(
            obj.rigidbody.freezeRotationX ? 0.0f : 1.0f,
            obj.rigidbody.freezeRotationY ? 0.0f : 1.0f,
            obj.rigidbody.freezeRotationZ ? 0.0f : 1.0f
        ));
    }

    if (obj.rigidbody.enabled && obj.rigidbody.isKinematic) {
        body->setCollisionFlags((body->getCollisionFlags() & ~btCollisionObject::CF_STATIC_OBJECT) | btCollisionObject::CF_KINEMATIC_OBJECT);
        body->setActivationState(DISABLE_DEACTIVATION);
    }

    if (obj.collider.enabled && obj.collider.isTrigger) {
        body->setCollisionFlags(body->getCollisionFlags() | btCollisionObject::CF_NO_CONTACT_RESPONSE);
    }

    dynamicsWorld->addRigidBody(body);
    if(mass>0){
        auto g=gravity*obj.rigidbody.gravityScale;
        body->setGravity(btVector3(g.x,g.y,g.z));
        if(obj.rigidbody.continuous && shape->isConvex() && !obj.collider.isTrigger){
            btVector3 lo,hi;shape->getAabb(btTransform::getIdentity(),lo,hi);
            btVector3 span=hi-lo;
            float radius=std::max(.0005f,.39f*span[span.minAxis()]);
            body->setCcdMotionThreshold(std::max(.001f,radius*.85f));
            body->setCcdSweptSphereRadius(radius);
        }
    }
    obj.rigidbody.rigidBody = body;
    obj.physicsWorldPos = worldPos;
    obj.physicsRotation = glm::mat4_cast(worldRot);
    rebuildConstraints();
}

void World::enableCharacterController(SceneObject& obj) {
    disableSoftBody(obj);
    disablePhysics(obj);
    disableCharacterController(obj);
    obj.character.enabled=true;
    obj.character.graceTime=obj.character.jumpTime=obj.character.previousFallSpeed=0;
    obj.character.isGrounded=false;obj.character.velocity={};
    if(!dynamicsWorld || !isGloballyActive(obj.id))return;
    obj.character.radius=std::clamp(obj.character.radius,.025f,30.f);
    obj.character.height=std::max(obj.character.height,2.f*obj.character.radius+.001f);
    float cylH=obj.character.height-2.f*obj.character.radius;
    btCollisionShape* shape = new btCapsuleShape(obj.character.radius, cylH);
    geometry[obj.id].shapes.emplace_back(shape);

    glm::vec3 wp = getWorldPosition(obj.id);
    btTransform t;
    t.setIdentity();
    t.setOrigin(btVector3(wp.x, wp.y, wp.z));

    btVector3 inertia(0, 0, 0);
    shape->calculateLocalInertia(75.0f, inertia);

    auto* motion = new btDefaultMotionState(t);
    btRigidBody::btRigidBodyConstructionInfo info(75.0f, motion, shape, inertia);
    auto* body = new btRigidBody(info);
    body->setUserIndex(obj.id);
    body->setAngularFactor(btVector3(0, 0, 0));
    body->setFriction(0.0f);
    body->setRollingFriction(0.0f);
    body->setRestitution(0.0f);
    body->setSleepingThresholds(0.0f, 0.0f);
    float ccdRad = std::max(0.05f, obj.character.radius * 0.65f);
    body->setCcdMotionThreshold(ccdRad * 0.45f);
    body->setCcdSweptSphereRadius(ccdRad);
    dynamicsWorld->addRigidBody(body);

    obj.character.enabled = true;
    body->setFlags(body->getFlags()|BT_DISABLE_WORLD_GRAVITY);
    body->setGravity(btVector3(0,-std::max(.0f,obj.character.gravity),0));
    obj.character.capsuleBody=body;
    obj.physicsScale=worldScale(obj.id);
}

void World::disableCharacterController(SceneObject& obj) {
    releaseBody(obj.character.capsuleBody);
    obj.character.enabled=false;obj.interpolate=false;
}

void World::updateCharacterGrab(const glm::vec3& camPos, const glm::vec3& camFront,
                                bool rmbDown, bool lmbDown, float scrollDelta, float dt) {
    if (!dynamicsWorld) return;
    glm::vec3 dir = (glm::length(camFront) > 0.0001f) ? glm::normalize(camFront) : glm::vec3(0, 0, -1);

    for (auto& chObj : objects) {
        if (!chObj.active || !chObj.character.enabled) continue;
        auto& ch = chObj.character;
        if (!ch.canGrab) {
            ch.grabbedObjectId = 0;
            continue;
        }

        bool rmbPressed = rmbDown && !ch.prevRmbDown;
        bool lmbPressed = lmbDown && !ch.prevLmbDown;
        ch.prevRmbDown = rmbDown;
        ch.prevLmbDown = lmbDown;

        if (!rmbDown) {
            ch.grabbedObjectId = 0;
            ch.grabbedSoftNode = -1;
            continue;
        }

        if (rmbPressed && ch.grabbedObjectId == 0) {
            glm::vec3 targetEnd = camPos + dir * ch.grabRange;
            btVector3 from(camPos.x, camPos.y, camPos.z);
            btVector3 to(targetEnd.x, targetEnd.y, targetEnd.z);
            btCollisionWorld::AllHitsRayResultCallback cb(from, to);
            dynamicsWorld->rayTest(from, to, cb);

            float bestFrac = 2.0f;
            int hitObjId = 0;
            for (int i = 0; i < cb.m_collisionObjects.size(); ++i) {
                const btCollisionObject* co = cb.m_collisionObjects[i];
                if (!co || co == ch.capsuleBody) continue;
                if (cb.m_hitFractions[i] < bestFrac) {
                    int candidateId = co->getUserIndex();
                    const SceneObject* cand = findById(candidateId);
                    bool validRigid = (cand && cand->active && cand->rigidbody.enabled && cand->rigidbody.rigidBody &&
                                       cand->rigidbody.mass > 0.0f && !cand->rigidbody.isKinematic);
                    bool validSoft = (cand && cand->active && cand->softbody.enabled && cand->softbody.btSoft &&
                                      cand->softbody.btSoft->m_nodes.size() > 0);
                    if (validRigid || validSoft) {
                        bestFrac = cb.m_hitFractions[i];
                        hitObjId = candidateId;
                    }
                }
            }

            // Fallback node-ray check for Ropes (which have links but no triangle faces)
            int fallbackRopeNode = -1;
            if (hitObjId == 0) {
                float bestRayDist = 0.45f;
                for (const auto& o : objects) {
                    if (!o.active || !o.softbody.enabled || !o.softbody.btSoft) continue;
                    const btSoftBody* psb = o.softbody.btSoft;
                    for (int ni = 0; ni < psb->m_nodes.size(); ++ni) {
                        if (psb->m_nodes[ni].m_im <= 0.0f) continue;
                        glm::vec3 np(psb->m_nodes[ni].m_x.x(), psb->m_nodes[ni].m_x.y(), psb->m_nodes[ni].m_x.z());
                        float tProj = std::clamp(glm::dot(np - camPos, dir), 0.3f, ch.grabRange);
                        glm::vec3 closestPt = camPos + dir * tProj;
                        float dRay = glm::distance(np, closestPt);
                        if (dRay < bestRayDist) {
                            bestRayDist = dRay;
                            hitObjId = o.id;
                            fallbackRopeNode = ni;
                            bestFrac = tProj / std::max(0.01f, ch.grabRange);
                        }
                    }
                }
            }

            if (hitObjId != 0) {
                ch.grabbedObjectId = hitObjId;
                ch.grabbedSoftNode = fallbackRopeNode;
                ch.currentGrabDist = std::clamp(bestFrac * ch.grabRange, 1.0f, ch.grabRange);

                if (const SceneObject* cand = findById(hitObjId)) {
                    if (cand->softbody.enabled && cand->softbody.btSoft && ch.grabbedSoftNode < 0) {
                        glm::vec3 hitPt = camPos + dir * (bestFrac * ch.grabRange);
                        const btSoftBody* psb = cand->softbody.btSoft;
                        float bestD2 = 1e9f;
                        int bestNi = 0;
                        for (int ni = 0; ni < psb->m_nodes.size(); ++ni) {
                            if (psb->m_nodes[ni].m_im <= 0.0f) continue;
                            glm::vec3 np(psb->m_nodes[ni].m_x.x(), psb->m_nodes[ni].m_x.y(), psb->m_nodes[ni].m_x.z());
                            float d2 = glm::dot(np - hitPt, np - hitPt);
                            if (d2 < bestD2) { bestD2 = d2; bestNi = ni; }
                        }
                        ch.grabbedSoftNode = bestNi;
                    }
                }
            }
        }

        if (ch.grabbedObjectId != 0) {
            ch.currentGrabDist = std::clamp(ch.currentGrabDist + scrollDelta * 0.35f, 1.0f, ch.grabRange);
            SceneObject* held = findById(ch.grabbedObjectId);
            if (!held || !held->active) {
                ch.grabbedObjectId = 0;
                ch.grabbedSoftNode = -1;
                continue;
            }

            if (held->softbody.enabled && held->softbody.btSoft) {
                btSoftBody* psb = held->softbody.btSoft;
                psb->activate(true);

                if (lmbPressed) {
                    psb->addVelocity(btVector3(dir.x * ch.throwForce, dir.y * ch.throwForce + 1.5f, dir.z * ch.throwForce));
                    ch.grabbedObjectId = 0;
                    ch.grabbedSoftNode = -1;
                    continue;
                }

                if (psb->m_nodes.size() > 0) {
                    int ni = std::clamp(ch.grabbedSoftNode, 0, psb->m_nodes.size() - 1);
                    btVector3 aPos = psb->m_nodes[ni].m_x;
                    glm::vec3 anchorPos(aPos.x(), aPos.y(), aPos.z());
                    glm::vec3 targetPos = camPos + dir * ch.currentGrabDist;
                    glm::vec3 delta = targetPos - anchorPos;
                    glm::vec3 pullVel = delta * 12.0f;
                    float spd = glm::length(pullVel);
                    if (spd > 22.0f) pullVel = (pullVel / spd) * 22.0f;
                    pullVel -= gravity * (dt * 0.5f);

                    float baseCarry = (held->softbody.pinMode == 0 && held->softbody.shape != SoftBodyShape::Rope) ? 0.30f : 0.0f;
                    for (int k = 0; k < psb->m_nodes.size(); ++k) {
                        if (psb->m_nodes[k].m_im <= 0.0f) continue;
                        btVector3 kp = psb->m_nodes[k].m_x;
                        glm::vec3 kPos(kp.x(), kp.y(), kp.z());
                        float d2 = glm::dot(kPos - anchorPos, kPos - anchorPos);
                        float w = std::max(baseCarry, std::exp(-d2 * 2.2f));
                        if (w > 0.02f) {
                            btVector3 vAdd(pullVel.x * w * 0.35f, pullVel.y * w * 0.35f, pullVel.z * w * 0.35f);
                            psb->m_nodes[k].m_v = psb->m_nodes[k].m_v * (1.0f - 0.30f * w) + vAdd * 2.85f;
                        }
                    }
                }
                continue;
            }

            if (!held->rigidbody.rigidBody) {
                ch.grabbedObjectId = 0;
                ch.grabbedSoftNode = -1;
                continue;
            }

            btRigidBody* rb = held->rigidbody.rigidBody;
            rb->activate(true);

            if (lmbPressed) {
                btVector3 tv(dir.x * ch.throwForce, dir.y * ch.throwForce + 1.5f, dir.z * ch.throwForce);
                rb->setLinearVelocity(tv);
                ch.grabbedObjectId = 0;
                ch.grabbedSoftNode = -1;
                continue;
            }

            btTransform tr = rb->getWorldTransform();
            btVector3 cur = tr.getOrigin();
            glm::vec3 targetPos = camPos + dir * ch.currentGrabDist;
            glm::vec3 diff = targetPos - glm::vec3(cur.x(), cur.y(), cur.z());
            glm::vec3 desiredVel = diff * 10.0f;
            float spd = glm::length(desiredVel);
            if (spd > 14.0f) desiredVel = (desiredVel / spd) * 14.0f;
            desiredVel -= gravity * (dt * 0.5f);
            rb->setLinearVelocity(btVector3(desiredVel.x, desiredVel.y, desiredVel.z));
            btVector3 ang = rb->getAngularVelocity();
            rb->setAngularVelocity(ang * 0.85f);
        }
    }
}

void World::releaseGrab() {
    for (auto& obj : objects) {
        obj.character.grabbedObjectId = 0;
        obj.character.grabbedSoftNode = -1;
    }
}

int World::getGrabbedObjectId() const {
    for (const auto& obj : objects) {
        if (obj.active && obj.character.enabled && obj.character.grabbedObjectId != 0) {
            return obj.character.grabbedObjectId;
        }
    }
    return 0;
}

void World::clearDynamicObjects() {
    std::vector<int> ids;
    for (const auto& obj : objects) {
        if (obj.rigidbody.enabled && obj.rigidbody.mass > 0.0f) ids.push_back(obj.id);
    }
    for (int id : ids) deleteObject(id);
}

void World::reindex() {
    byId.clear();children.clear();
    for(size_t i=0;i<objects.size();++i){
        auto& o=objects[i];byId[o.id]=i;
        if(o.parentId)children[o.parentId].push_back(o.id);
    }
}

SceneObject* World::findById(int id) {
    return const_cast<SceneObject*>(static_cast<const World&>(*this).findById(id));
}

bool World::isGloballyActive(int id) const {
    const SceneObject* obj = findById(id);
    if (!obj || !obj->active) return false;
    int cur = obj->parentId;
    size_t guard=0;
    while(cur && guard++<objects.size()){
        const SceneObject* p = findById(cur);
        if (!p || !p->active) return false;
        cur = p->parentId;
    }
    return true;
}

const SceneObject* World::findById(int id) const {
    auto it = byId.find(id);
    if (it != byId.end() && it->second < objects.size() && objects[it->second].id == id)
        return &objects[it->second];
    return nullptr;
}

SceneObject* World::findByName(const std::string& name) {
    for (auto& obj : objects) if (obj.name == name) return &obj;
    return nullptr;
}

glm::mat4 World::getWorldMatrix(int id) const {
    const SceneObject* obj = findById(id);
    if (!obj) return glm::mat4(1.0f);
    if (obj->rigidbody.enabled && obj->rigidbody.rigidBody && obj->usePhysicsRotation) {
        return glm::translate(glm::mat4(1.0f), obj->physicsWorldPos) * obj->physicsRotation * glm::scale(glm::mat4(1.0f), obj->physicsScale);
    }
    if (obj->softbody.enabled && obj->softbody.btSoft && obj->usePhysicsRotation) {
        return glm::translate(glm::mat4(1.0f), obj->physicsWorldPos) * glm::scale(glm::mat4(1.0f), obj->physicsScale);
    }
    if (obj->parentId != 0) {
        return getWorldMatrix(obj->parentId) * obj->getLocalMatrix();
    }
    return obj->getLocalMatrix();
}

glm::vec3 World::getWorldPosition(int id) const {
    return glm::vec3(getWorldMatrix(id)[3]);
}

glm::quat World::getWorldRotation(int id) const {
    auto* o=findById(id);
    if(!o)return glm::quat(1,0,0,0);
    if(o->usePhysicsRotation && o->rigidbody.rigidBody)return glm::normalize(glm::quat_cast(o->physicsRotation));
    glm::quat q(glm::radians(o->rotation));
    return o->parentId?glm::normalize(getWorldRotation(o->parentId)*q):q;
}

glm::vec3 World::getWorldForward(int id) const {
    glm::mat4 m = getWorldMatrix(id);
    glm::vec3 f = glm::vec3(m * glm::vec4(0.0f, 0.0f, -1.0f, 0.0f));
    float len = glm::length(f);
    return (len > 0.0001f) ? (f / len) : glm::vec3(0.0f, 0.0f, -1.0f);
}

void World::applyImpulse(SceneObject* obj, const glm::vec3& impulse) {
    if (!obj) return;
    if (obj->softbody.enabled && obj->softbody.btSoft) {
        float m = std::max(0.2f, obj->softbody.mass);
        obj->softbody.btSoft->activate(true);
        obj->softbody.btSoft->addVelocity(btVector3(impulse.x / m, impulse.y / m, impulse.z / m));
        return;
    }
    if (!obj->rigidbody.rigidBody) return;
    obj->rigidbody.rigidBody->activate(true);
    obj->rigidbody.rigidBody->applyCentralImpulse(btVector3(impulse.x, impulse.y, impulse.z));
}

void World::setGravity(const glm::vec3& g) {
    gravity = g;
    if (dynamicsWorld) {
        dynamicsWorld->setGravity(btVector3(g.x, g.y, g.z));
        dynamicsWorld->getWorldInfo().m_gravity = btVector3(g.x, g.y, g.z);
        for (auto& obj : objects) {
            if(auto* body=obj.rigidbody.rigidBody){
                if(body->getInvMass()>0){
                    glm::vec3 a=g*obj.rigidbody.gravityScale;
                    body->setGravity(btVector3(a.x,a.y,a.z));
                    body->activate(true);
                }
            }
            if (obj.softbody.btSoft) obj.softbody.btSoft->activate(true);
        }
    }
}

void World::physicsPreTickCallback(btDynamicsWorld* world, btScalar timeStep) {
    if (!world) return;
    World* self = static_cast<World*>(world->getWorldUserInfo());
    if(self)self->applyForceFields(float(timeStep));
}

void World::applyForceFields(float fixedStep) {
    for (const auto& ffObj : objects) {
        if(!ffObj.forceField.enabled || !isGloballyActive(ffObj.id))continue;
        const auto& ff = ffObj.forceField;
        float rad = std::max(0.1f, ff.radius);
        glm::vec3 ffCenter = getWorldPosition(ffObj.id);
        glm::vec3 localDir = (glm::length(ff.direction) > 0.0001f) ? glm::normalize(ff.direction) : glm::vec3(1, 0, 0);
        glm::vec3 worldDir = glm::normalize(glm::mat3_cast(getWorldRotation(ffObj.id)) * localDir);

        auto computeAccel = [&](const glm::vec3& targetPos) -> glm::vec3 {
            glm::vec3 offset = targetPos - ffCenter;
            float dist = glm::length(offset);
            if (dist > rad) return glm::vec3(0.0f);
            float falloff = 1.0f - (dist / rad);
            glm::vec3 dirToTarget = (dist > 0.001f) ? (offset / dist) : glm::vec3(0, 1, 0);
            switch (ff.type) {
                case ForceFieldType::DirectionalWind:
                    return worldDir * ff.strength * (0.35f + 0.65f * falloff);
                case ForceFieldType::RadialAttract:
                    return -dirToTarget * ff.strength * falloff;
                case ForceFieldType::RadialRepel:
                    return dirToTarget * ff.strength * falloff;
                case ForceFieldType::Vortex: {
                    glm::vec3 tang = glm::cross(worldDir, dirToTarget);
                    if (glm::length(tang) > 0.001f) tang = glm::normalize(tang);
                    return tang * ff.strength * falloff - dirToTarget * (ff.strength * 0.45f * falloff) + worldDir * (ff.strength * 0.25f * falloff);
                }
            }
            return glm::vec3(0.0f);
        };

        for (auto& o : objects) {
            if (!o.active || o.id == ffObj.id) continue;
            if (ff.affectRigidBodies && o.rigidbody.enabled && o.rigidbody.rigidBody && o.rigidbody.mass > 0.0f && !o.rigidbody.isKinematic) {
                btTransform tr = o.rigidbody.rigidBody->getWorldTransform();
                glm::vec3 wp(tr.getOrigin().x(), tr.getOrigin().y(), tr.getOrigin().z());
                glm::vec3 acc = computeAccel(wp);
                if (glm::length(acc) > 0.0001f) {
                    o.rigidbody.rigidBody->activate(true);
                    o.rigidbody.rigidBody->applyCentralForce(btVector3(acc.x * o.rigidbody.mass, acc.y * o.rigidbody.mass, acc.z * o.rigidbody.mass));
                }
            }
            if (ff.affectSoftBodies && o.softbody.enabled && o.softbody.btSoft) {
                btSoftBody* psb = o.softbody.btSoft;
                bool touched = false;
                for (int ni = 0; ni < psb->m_nodes.size(); ++ni) {
                    if (psb->m_nodes[ni].m_im <= 0.0f) continue;
                    btVector3 np = psb->m_nodes[ni].m_x;
                    glm::vec3 acc = computeAccel(glm::vec3(np.x(), np.y(), np.z()));
                    if (glm::length(acc) > 0.0001f) {
                        psb->addVelocity(btVector3(acc.x * fixedStep, acc.y * fixedStep, acc.z * fixedStep), ni);
                        touched = true;
                    }
                }
                if (touched) psb->activate(true);
            }
            if (ff.affectCharacter && o.character.enabled && o.character.capsuleBody) {
                btTransform tr = o.character.capsuleBody->getWorldTransform();
                glm::vec3 wp(tr.getOrigin().x(), tr.getOrigin().y(), tr.getOrigin().z());
                glm::vec3 acc = computeAccel(wp);
                if (glm::length(acc) > 0.0001f) {
                    o.character.capsuleBody->activate(true);
                    o.character.capsuleBody->applyCentralForce(btVector3(acc.x * 75.0f, acc.y * 75.0f, acc.z * 75.0f));
                }
            }
        }
    }
}

void World::spawnDecal(const glm::vec3& pos, const glm::vec3& normal, const glm::vec2& size,
                       const std::string& texturePath, float lifetime, const glm::vec4& color, int owner) {
    if (decals.size() >= 250) {
        decals.erase(decals.begin());
    }
    DecalInstance d;
    d.position = pos;
    d.normal = (glm::dot(normal, normal) > 0.0001f) ? glm::normalize(normal) : glm::vec3(0, 1, 0);
    if (owner && findById(owner)) {
        const auto model = getWorldMatrix(owner);
        if (std::abs(glm::determinant(glm::mat3(model))) > 1.e-10f) {
            d.owner = owner;
            d.position = glm::vec3(glm::inverse(model) * glm::vec4(pos, 1));
            d.normal = glm::transpose(glm::mat3(model)) * d.normal;
        }
    }
    d.size = size;
    d.texturePath = texturePath;
    d.lifetime = lifetime;
    d.maxLifetime = lifetime;
    d.color = color;
    decals.push_back(d);
}

void World::updateDecals(float dt) {
    for (auto it = decals.begin(); it != decals.end();) {
        it->lifetime -= dt;
        if (it->lifetime <= 0.0f || (it->owner && !findById(it->owner))) {
            it = decals.erase(it);
        } else {
            ++it;
        }
    }
}

void World::stepParticles(float dt) {
    for (auto& obj : objects) {
        if (!obj.active || !obj.particles.enabled) continue;
        auto& ps = obj.particles;
        ps.emitTimer += dt;
        float emitInterval = (ps.emissionRate > 0.0f) ? (1.0f / ps.emissionRate) : 0.05f;

        glm::vec3 worldPos = getWorldPosition(obj.id);

        while (ps.emitTimer >= emitInterval && (int)ps.particles.size() < ps.maxParticles) {
            ps.emitTimer -= emitInterval;
            Particle p;
            float rx = ((rand() % 100) / 50.0f - 1.0f) * 0.15f;
            float ry = ((rand() % 100) / 50.0f - 1.0f) * 0.15f;
            float rz = ((rand() % 100) / 50.0f - 1.0f) * 0.15f;
            p.position = worldPos + glm::vec3(rx, ry, rz);

            float vx = glm::mix(ps.velocityMin.x, ps.velocityMax.x, (rand() % 100) / 100.0f);
            float vy = glm::mix(ps.velocityMin.y, ps.velocityMax.y, (rand() % 100) / 100.0f);
            float vz = glm::mix(ps.velocityMin.z, ps.velocityMax.z, (rand() % 100) / 100.0f);
            p.velocity = glm::vec3(vx, vy, vz);

            p.lifetime = 0.0f;
            p.maxLifetime = ps.lifetime;
            p.size = ps.startSize;
            p.color = glm::vec4(ps.startColor, 1.0f);
            ps.particles.push_back(p);
        }

        for (auto it = ps.particles.begin(); it != ps.particles.end();) {
            it->lifetime += dt;
            if (it->lifetime >= it->maxLifetime) {
                it = ps.particles.erase(it);
            } else {
                it->position += it->velocity * dt;
                it->velocity.y += ps.gravity * dt;
                float t = it->lifetime / it->maxLifetime;
                it->color = glm::vec4(glm::mix(ps.startColor, ps.endColor, t), 1.0f - t);
                it->size = glm::mix(ps.startSize, ps.endSize, t);
                ++it;
            }
        }
    }
}

RaycastHit World::raycast(const glm::vec3& origin, const glm::vec3& direction, float maxDistance) {
    RaycastHit res;
    if (!dynamicsWorld) return res;
    glm::vec3 dir = (glm::length(direction) > 0.0001f) ? glm::normalize(direction) : glm::vec3(0, 0, -1);
    glm::vec3 target = origin + dir * maxDistance;

    btVector3 from(origin.x, origin.y, origin.z);
    btVector3 to(target.x, target.y, target.z);
    btCollisionWorld::ClosestRayResultCallback callback(from, to);
    dynamicsWorld->rayTest(from, to, callback);

    if (callback.hasHit()) {
        res.hit = true;
        res.point = glm::vec3(callback.m_hitPointWorld.x(), callback.m_hitPointWorld.y(), callback.m_hitPointWorld.z());
        res.normal = glm::vec3(callback.m_hitNormalWorld.x(), callback.m_hitNormalWorld.y(), callback.m_hitNormalWorld.z());
        res.distance = glm::distance(origin, res.point);
        if (callback.m_collisionObject) {
            res.objectId = callback.m_collisionObject->getUserIndex();
        }
    }
    return res;
}

void World::removeConstraintsForObject(int objectId) {
    if(constraints.empty())return;
    for (auto& o : objects) {
        if (o.joint.btConstraint && (o.id == objectId || o.joint.connectedObjectId == objectId)) {
            if (dynamicsWorld) {
                dynamicsWorld->removeConstraint(o.joint.btConstraint);
            }
            auto it = std::find(constraints.begin(), constraints.end(), o.joint.btConstraint);
            if (it != constraints.end()) constraints.erase(it);
            delete o.joint.btConstraint;
            o.joint.btConstraint = nullptr;
        }
    }
}

void World::rebuildConstraints() {
    if(!dynamicsWorld || restoring)return;

    auto makeConeFrame = [](const glm::vec3& xDir, const glm::vec3& origin) {
        glm::vec3 x = (glm::length(xDir) > 0.0001f) ? glm::normalize(xDir) : glm::vec3(1, 0, 0);
        glm::vec3 refUp = (std::abs(x.y) < 0.99f) ? glm::vec3(0, 1, 0) : glm::vec3(1, 0, 0);
        glm::vec3 z = glm::normalize(glm::cross(x, refUp));
        glm::vec3 y = glm::normalize(glm::cross(z, x));
        btTransform f;
        f.setIdentity();
        f.setBasis(btMatrix3x3(
            x.x, y.x, z.x,
            x.y, y.y, z.y,
            x.z, y.z, z.z
        ));
        f.setOrigin(btVector3(origin.x, origin.y, origin.z));
        return f;
    };

    for (auto& obj : objects) {
        if (!obj.active || !obj.joint.enabled || obj.joint.connectedObjectId == 0 || obj.joint.type == JointType::None) {
            if (obj.joint.btConstraint) {
                dynamicsWorld->removeConstraint(obj.joint.btConstraint);
                auto it = std::find(constraints.begin(), constraints.end(), obj.joint.btConstraint);
                if (it != constraints.end()) constraints.erase(it);
                delete obj.joint.btConstraint;
                obj.joint.btConstraint = nullptr;
            }
            continue;
        }

        if (obj.joint.btConstraint) continue; // already built and active

        SceneObject* target = findById(obj.joint.connectedObjectId);
        if (!target || !target->active || !obj.rigidbody.rigidBody || !target->rigidbody.rigidBody) continue;

        btRigidBody* rbA = obj.rigidbody.rigidBody;
        btRigidBody* rbB = target->rigidbody.rigidBody;
        rbA->activate(true);
        rbB->activate(true);

        btTypedConstraint* c = nullptr;
        btVector3 anchA(obj.joint.anchor.x, obj.joint.anchor.y, obj.joint.anchor.z);
        btVector3 anchB(obj.joint.connectedAnchor.x, obj.joint.connectedAnchor.y, obj.joint.connectedAnchor.z);
        glm::vec3 ax = (glm::length(obj.joint.axis) > 0.0001f) ? glm::normalize(obj.joint.axis) : glm::vec3(1, 0, 0);
        btVector3 btAx(ax.x, ax.y, ax.z);

        if (obj.joint.type == JointType::Point2Point) {
            c = new btPoint2PointConstraint(*rbA, *rbB, anchA, anchB);
        } else if (obj.joint.type == JointType::Hinge) {
            auto* hinge = new btHingeConstraint(*rbA, *rbB, anchA, anchB, btAx, btAx);
            hinge->setLimit(obj.joint.limitLow, obj.joint.limitHigh, 0.9f, 0.3f, 1.0f);
            c = hinge;
        } else if (obj.joint.type == JointType::ConeTwist) {
            btTransform fA = makeConeFrame(ax, obj.joint.anchor);
            btTransform fB = makeConeFrame(ax, obj.joint.connectedAnchor);
            auto* cone = new btConeTwistConstraint(*rbA, *rbB, fA, fB);
            cone->setLimit(std::abs(obj.joint.limitHigh), std::abs(obj.joint.limitLow), std::abs(obj.joint.twistLimit), 0.8f, 0.3f, 1.0f);
            cone->setDamping(0.35f);
            c = cone;
        }

        if (c) {
            // Keep jointed limbs (ragdoll) on exact collider shapes rather than spherical CCD at normal speeds
            rbA->setCcdMotionThreshold(0.55f);
            dynamicsWorld->addConstraint(c, obj.joint.disableCollision);
            obj.joint.btConstraint = c;
            constraints.push_back(c);
        }
    }
}

SceneObject* World::spawnRagdoll(const glm::vec3& rootPos) {
    SceneObject* root = createObject("Ragdoll", ObjectShape::Empty, rootPos, glm::vec3(1.0f));
    int rootId = root->id;

    // Store IDs (NOT pointers, because createObject pushes to std::vector and can reallocate!)
    auto makeLimb = [&](const std::string& name, ObjectShape shape, ColliderShape colShape,
                        const glm::vec3& localOffset, const glm::vec3& scale, float mass, const glm::vec3& col,
                        float capsuleHeightRatio = 1.0f) -> int {
        SceneObject* limb = createObject(name, shape, localOffset, scale, rootId);
        limb->mesh.albedo = col;
        limb->collider.shape = colShape;
        limb->collider.size = glm::vec3(1.0f);
        limb->collider.radius = 0.5f;
        limb->collider.height = capsuleHeightRatio;
        limb->rigidbody.linearDamping = 0.12f;
        limb->rigidbody.angularDamping = 0.45f;
        limb->rigidbody.friction = 0.75f;
        enablePhysics(*limb, mass);
        return limb->id;
    };

    glm::vec3 skinCol  = glm::vec3(0.86f, 0.72f, 0.62f);
    glm::vec3 shirtCol = glm::vec3(0.24f, 0.48f, 0.78f);
    glm::vec3 pantsCol = glm::vec3(0.18f, 0.21f, 0.28f);
    glm::vec3 shoeCol  = glm::vec3(0.10f, 0.10f, 0.12f);

    int pelvisId  = makeLimb("Pelvis",     ObjectShape::Box,      ColliderShape::Box,     glm::vec3(0.0f,  0.98f, 0.0f), glm::vec3(0.36f, 0.24f, 0.22f), 12.0f, pantsCol);
    int torsoId   = makeLimb("Torso",      ObjectShape::Box,      ColliderShape::Box,     glm::vec3(0.0f,  1.38f, 0.0f), glm::vec3(0.40f, 0.46f, 0.22f), 16.0f, shirtCol);
    int headId    = makeLimb("Head",       ObjectShape::Sphere,   ColliderShape::Sphere,  glm::vec3(0.0f,  1.82f, 0.0f), glm::vec3(0.30f, 0.32f, 0.30f), 5.0f,  skinCol);

    int armLUpId  = makeLimb("UpperArm_L", ObjectShape::Cylinder, ColliderShape::Capsule, glm::vec3(-0.30f, 1.41f, 0.0f), glm::vec3(0.14f, 0.34f, 0.14f), 3.0f, shirtCol, 0.58f);
    int armLLoId  = makeLimb("Forearm_L",  ObjectShape::Cylinder, ColliderShape::Capsule, glm::vec3(-0.30f, 1.03f, 0.0f), glm::vec3(0.12f, 0.34f, 0.12f), 2.5f, skinCol,  0.62f);

    int armRUpId  = makeLimb("UpperArm_R", ObjectShape::Cylinder, ColliderShape::Capsule, glm::vec3( 0.30f, 1.41f, 0.0f), glm::vec3(0.14f, 0.34f, 0.14f), 3.0f, shirtCol, 0.58f);
    int armRLoId  = makeLimb("Forearm_R",  ObjectShape::Cylinder, ColliderShape::Capsule, glm::vec3( 0.30f, 1.03f, 0.0f), glm::vec3(0.12f, 0.34f, 0.12f), 2.5f, skinCol,  0.62f);

    int legLUpId  = makeLimb("Thigh_L",    ObjectShape::Cylinder, ColliderShape::Capsule, glm::vec3(-0.12f, 0.62f, 0.0f), glm::vec3(0.16f, 0.42f, 0.16f), 6.5f, pantsCol, 0.62f);
    int legLLoId  = makeLimb("Shin_L",     ObjectShape::Cylinder, ColliderShape::Capsule, glm::vec3(-0.12f, 0.20f, 0.0f), glm::vec3(0.13f, 0.40f, 0.13f), 5.0f, shoeCol,  0.67f);

    int legRUpId  = makeLimb("Thigh_R",    ObjectShape::Cylinder, ColliderShape::Capsule, glm::vec3( 0.12f, 0.62f, 0.0f), glm::vec3(0.16f, 0.42f, 0.16f), 6.5f, pantsCol, 0.62f);
    int legRLoId  = makeLimb("Shin_R",     ObjectShape::Cylinder, ColliderShape::Capsule, glm::vec3( 0.12f, 0.20f, 0.0f), glm::vec3(0.13f, 0.40f, 0.13f), 5.0f, shoeCol,  0.67f);

    auto setHinge = [&](int childId, int parentBodyId, glm::vec3 ancA, glm::vec3 ancB, glm::vec3 axis, float lowLim, float hiLim) {
        if (SceneObject* o = findById(childId)) {
            o->joint.enabled = true;
            o->joint.type = JointType::Hinge;
            o->joint.connectedObjectId = parentBodyId;
            o->joint.anchor = ancA;
            o->joint.connectedAnchor = ancB;
            o->joint.axis = axis;
            o->joint.limitLow = lowLim;
            o->joint.limitHigh = hiLim;
            o->joint.disableCollision = true;
        }
    };

    auto setCone = [&](int childId, int parentBodyId, glm::vec3 ancA, glm::vec3 ancB, glm::vec3 axis, float s1, float s2, float twist) {
        if (SceneObject* o = findById(childId)) {
            o->joint.enabled = true;
            o->joint.type = JointType::ConeTwist;
            o->joint.connectedObjectId = parentBodyId;
            o->joint.anchor = ancA;
            o->joint.connectedAnchor = ancB;
            o->joint.axis = axis;
            o->joint.limitHigh = s1;
            o->joint.limitLow = s2;
            o->joint.twistLimit = twist;
            o->joint.disableCollision = true;
        }
    };

    // Spine & Neck
    setHinge(torsoId,  pelvisId, glm::vec3(0.0f, -0.24f, 0.0f), glm::vec3(0.0f, 0.16f, 0.0f), glm::vec3(1, 0, 0), -0.45f, 0.75f);
    setCone (headId,   torsoId,  glm::vec3(0.0f, -0.18f, 0.0f), glm::vec3(0.0f, 0.26f, 0.0f), glm::vec3(0, 1, 0),  0.65f, 0.65f, 0.55f);

    // Arms (Shoulders & Elbows)
    setCone (armLUpId, torsoId,  glm::vec3( 0.07f, 0.17f, 0.0f), glm::vec3(-0.23f, 0.20f, 0.0f), glm::vec3(-1, 0, 0), 1.35f, 1.35f, 0.65f);
    setHinge(armLLoId, armLUpId, glm::vec3( 0.0f,  0.19f, 0.0f), glm::vec3( 0.0f, -0.19f, 0.0f), glm::vec3( 1, 0, 0), -0.10f, 2.25f);

    setCone (armRUpId, torsoId,  glm::vec3(-0.07f, 0.17f, 0.0f), glm::vec3( 0.23f, 0.20f, 0.0f), glm::vec3( 1, 0, 0), 1.35f, 1.35f, 0.65f);
    setHinge(armRLoId, armRUpId, glm::vec3( 0.0f,  0.19f, 0.0f), glm::vec3( 0.0f, -0.19f, 0.0f), glm::vec3( 1, 0, 0), -0.10f, 2.25f);

    // Legs (Hips & Knees)
    setCone (legLUpId, pelvisId, glm::vec3( 0.0f,  0.22f, 0.0f), glm::vec3(-0.12f, -0.14f, 0.0f), glm::vec3(0, -1, 0), 1.15f, 0.75f, 0.40f);
    setHinge(legLLoId, legLUpId, glm::vec3( 0.0f,  0.21f, 0.0f), glm::vec3( 0.0f,  -0.21f, 0.0f), glm::vec3(1,  0, 0), -2.25f, 0.08f);

    setCone (legRUpId, pelvisId, glm::vec3( 0.0f,  0.22f, 0.0f), glm::vec3( 0.12f, -0.14f, 0.0f), glm::vec3(0, -1, 0), 1.15f, 0.75f, 0.40f);
    setHinge(legRLoId, legRUpId, glm::vec3( 0.0f,  0.21f, 0.0f), glm::vec3( 0.0f,  -0.21f, 0.0f), glm::vec3(1,  0, 0), -2.25f, 0.08f);

    rebuildConstraints();
    return findById(rootId);
}

void World::disableSoftBody(SceneObject& obj) {
    if (obj.softbody.btSoft && dynamicsWorld) {
        dynamicsWorld->removeSoftBody(obj.softbody.btSoft);
        delete obj.softbody.btSoft;
    }
    obj.softbody.btSoft = nullptr;
    obj.softbody.surfaceTris.clear();
    obj.softbody.renderVerts.clear();
    obj.softbody.enabled = false;
    obj.usePhysicsRotation = false;
}

void World::enableSoftBody(SceneObject& obj, SoftBodyShape sbShape) {
    disablePhysics(obj);
    disableCharacterController(obj);
    disableSoftBody(obj);

    obj.softbody.enabled = true;
    obj.softbody.shape = sbShape;
    switch (sbShape) {
        case SoftBodyShape::JellyCube:
            obj.softbody.resolution = 4;
            obj.softbody.mass = 6.0f;
            obj.softbody.stiffness = 0.085f;
            obj.softbody.poseMatch = 0.16f;
            obj.softbody.volumePreserve = 2.4f;
            obj.softbody.pressure = 0.0f;
            obj.softbody.damping = 0.002f;
            obj.softbody.friction = 0.55f;
            obj.softbody.opacity = 0.78f;
            obj.softbody.sssStrength = 0.95f;
            obj.softbody.pinMode = 0;
            break;
        case SoftBodyShape::JellySphere:
            obj.softbody.resolution = 4;
            obj.softbody.mass = 5.5f;
            obj.softbody.stiffness = 0.080f;
            obj.softbody.poseMatch = 0.15f;
            obj.softbody.volumePreserve = 2.4f;
            obj.softbody.pressure = 38.0f;
            obj.softbody.damping = 0.002f;
            obj.softbody.friction = 0.55f;
            obj.softbody.opacity = 0.76f;
            obj.softbody.sssStrength = 1.10f;
            obj.softbody.pinMode = 0;
            break;
        case SoftBodyShape::Cloth:
            obj.softbody.resolution = 20;
            obj.softbody.mass = 36.0f;
            obj.softbody.stiffness = 0.88f;
            obj.softbody.poseMatch = 0.0f;
            obj.softbody.volumePreserve = 0.0f;
            obj.softbody.pressure = 0.0f;
            obj.softbody.damping = 0.04f;
            obj.softbody.friction = 0.75f;
            obj.softbody.opacity = 1.0f;
            obj.softbody.sssStrength = 0.20f;
            obj.softbody.pinMode = 1;
            break;
        case SoftBodyShape::Rope:
            obj.softbody.resolution = 26;
            obj.softbody.mass = 2.4f;
            obj.softbody.stiffness = 0.90f;
            obj.softbody.poseMatch = 0.0f;
            obj.softbody.volumePreserve = 0.0f;
            obj.softbody.pressure = 0.0f;
            obj.softbody.damping = 0.04f;
            obj.softbody.friction = 0.65f;
            obj.softbody.opacity = 1.0f;
            obj.softbody.sssStrength = 0.0f;
            obj.softbody.pinMode = 1;
            break;
    }
    rebuildSoftBody(obj);
}

void World::rebuildSoftBody(SceneObject& obj) {
    if (obj.softbody.btSoft && dynamicsWorld) {
        dynamicsWorld->removeSoftBody(obj.softbody.btSoft);
        delete obj.softbody.btSoft;
        obj.softbody.btSoft = nullptr;
    }
    obj.softbody.surfaceTris.clear();
    obj.softbody.renderVerts.clear();
    obj.usePhysicsRotation = false;

    if(!dynamicsWorld || !obj.softbody.enabled || !isGloballyActive(obj.id))return;
    obj.physicsScale=worldScale(obj.id);

    auto& sb = obj.softbody;
    glm::mat4 worldMat = obj.getLocalMatrix();
    if (obj.parentId != 0) worldMat = getWorldMatrix(obj.parentId) * worldMat;
    obj.physicsWorldPos = glm::vec3(worldMat[3]);

    bool flipWind = (glm::determinant(glm::mat3(worldMat)) < 0.0f);

    std::vector<btVector3> nodeCoords;
    std::vector<btScalar> nodeMasses;

    if (sb.shape == SoftBodyShape::JellyCube || sb.shape == SoftBodyShape::JellySphere) {
        int res = std::clamp(sb.resolution, 2, 7);
        int N = res + 1;
        nodeCoords.resize(N * N * N);
        nodeMasses.assign(N * N * N, 1.0f);

        auto idx = [N](int x, int y, int z) { return (y * N + z) * N + x; };
        for (int y = 0; y < N; ++y) {
            for (int z = 0; z < N; ++z) {
                for (int x = 0; x < N; ++x) {
                    float fx = -1.0f + 2.0f * static_cast<float>(x) / static_cast<float>(res);
                    float fy = -1.0f + 2.0f * static_cast<float>(y) / static_cast<float>(res);
                    float fz = -1.0f + 2.0f * static_cast<float>(z) / static_cast<float>(res);
                    glm::vec3 localPos;
                    glm::vec3 cubePt = glm::vec3(fx, fy, fz) * 0.5f;
                    float rInf = std::max({ std::abs(fx), std::abs(fy), std::abs(fz) });
                    float r2 = std::sqrt(fx * fx + fy * fy + fz * fz);
                    glm::vec3 sphPt = (r2 > 1e-4f) ? (glm::vec3(fx, fy, fz) * (rInf * 0.5f / r2)) : glm::vec3(0.0f);
                    if (sb.shape == SoftBodyShape::JellySphere) {
                        localPos = sphPt;
                    } else {
                        // Subtle rounded bevels so gelatin cube looks soft and jiggly instead of rigid block
                        localPos = glm::mix(cubePt, sphPt, 0.22f);
                    }
                    glm::vec3 wp = glm::vec3(worldMat * glm::vec4(localPos, 1.0f));
                    nodeCoords[idx(x, y, z)] = btVector3(wp.x, wp.y, wp.z);
                }
            }
        }

        btSoftBody* psb = new btSoftBody(&dynamicsWorld->getWorldInfo(), static_cast<int>(nodeCoords.size()),
                                         nodeCoords.data(), nodeMasses.data());
        std::unordered_set<uint64_t> linkSet;
        auto addLink = [&](int a, int b) {
            if (a == b) return;
            int lo = std::min(a, b), hi = std::max(a, b);
            uint64_t key = (static_cast<uint64_t>(lo) << 24) | static_cast<uint64_t>(hi);
            if (linkSet.insert(key).second) psb->appendLink(lo, hi);
        };

        // Dense 3D volumetric cell lattice (axial + face diagonals + 4 body X-braces per voxel)
        for (int y = 0; y < res; ++y) {
            for (int z = 0; z < res; ++z) {
                for (int x = 0; x < res; ++x) {
                    int n000 = idx(x,   y,   z  ), n100 = idx(x+1, y,   z  );
                    int n010 = idx(x,   y+1, z  ), n110 = idx(x+1, y+1, z  );
                    int n001 = idx(x,   y,   z+1), n101 = idx(x+1, y,   z+1);
                    int n011 = idx(x,   y+1, z+1), n111 = idx(x+1, y+1, z+1);

                    // 12 edges
                    addLink(n000, n100); addLink(n010, n110); addLink(n001, n101); addLink(n011, n111);
                    addLink(n000, n010); addLink(n100, n110); addLink(n001, n011); addLink(n101, n111);
                    addLink(n000, n001); addLink(n100, n101); addLink(n010, n011); addLink(n110, n111);

                    // 12 face diagonals
                    addLink(n000, n110); addLink(n100, n010);
                    addLink(n001, n111); addLink(n101, n011);
                    addLink(n000, n011); addLink(n001, n010);
                    addLink(n100, n111); addLink(n101, n110);
                    addLink(n000, n101); addLink(n100, n001);
                    addLink(n010, n111); addLink(n110, n011);

                    // 4 internal space diagonals (prevents pancake collapse!)
                    addLink(n000, n111);
                    addLink(n100, n011);
                    addLink(n010, n101);
                    addLink(n001, n110);
                }
            }
        }

        auto addQuad = [&](int a, int b, int c, int d, glm::vec2 ua, glm::vec2 ub, glm::vec2 uc, glm::vec2 ud) {
            if (flipWind) {
                psb->appendFace(a, c, b);
                psb->appendFace(a, d, c);
                sb.surfaceTris.push_back({ a, c, b, ua, uc, ub });
                sb.surfaceTris.push_back({ a, d, c, ua, ud, uc });
            } else {
                psb->appendFace(a, b, c);
                psb->appendFace(a, c, d);
                sb.surfaceTris.push_back({ a, b, c, ua, ub, uc });
                sb.surfaceTris.push_back({ a, c, d, ua, uc, ud });
            }
        };

        float invR = 1.0f / static_cast<float>(res);
        // Front (+Z) & Back (-Z)
        for (int y = 0; y < res; ++y) {
            for (int x = 0; x < res; ++x) {
                float u0 = x * invR, u1 = (x + 1) * invR, v0 = y * invR, v1 = (y + 1) * invR;
                addQuad(idx(x, y, res), idx(x+1, y, res), idx(x+1, y+1, res), idx(x, y+1, res),
                        {u0,v0}, {u1,v0}, {u1,v1}, {u0,v1});
                addQuad(idx(x+1, y, 0), idx(x, y, 0), idx(x, y+1, 0), idx(x+1, y+1, 0),
                        {u0,v0}, {u1,v0}, {u1,v1}, {u0,v1});
            }
        }
        // Right (+X) & Left (-X)
        for (int y = 0; y < res; ++y) {
            for (int z = 0; z < res; ++z) {
                float u0 = z * invR, u1 = (z + 1) * invR, v0 = y * invR, v1 = (y + 1) * invR;
                addQuad(idx(res, y, z+1), idx(res, y, z), idx(res, y+1, z), idx(res, y+1, z+1),
                        {u0,v0}, {u1,v0}, {u1,v1}, {u0,v1});
                addQuad(idx(0, y, z), idx(0, y, z+1), idx(0, y+1, z+1), idx(0, y+1, z),
                        {u0,v0}, {u1,v0}, {u1,v1}, {u0,v1});
            }
        }
        // Top (+Y) & Bottom (-Y)
        for (int z = 0; z < res; ++z) {
            for (int x = 0; x < res; ++x) {
                float u0 = x * invR, u1 = (x + 1) * invR, v0 = z * invR, v1 = (z + 1) * invR;
                addQuad(idx(x, res, z+1), idx(x+1, res, z+1), idx(x+1, res, z), idx(x, res, z),
                        {u0,v0}, {u1,v0}, {u1,v1}, {u0,v1});
                addQuad(idx(x, 0, z), idx(x+1, 0, z), idx(x+1, 0, z+1), idx(x, 0, z+1),
                        {u0,v0}, {u1,v0}, {u1,v1}, {u0,v1});
            }
        }

        psb->setTotalMass(std::max(0.2f, sb.mass), false);

        if (sb.pinMode == 4 || sb.pinMode == 1) {
            for (int z = 0; z < N; ++z)
                for (int x = 0; x < N; ++x)
                    psb->setMass(idx(x, 0, z), 0.0f);
        }

        psb->setPose(sb.volumePreserve > 0.01f, sb.poseMatch > 0.01f);
        psb->randomizeConstraints();
        sb.btSoft = psb;
    } else if (sb.shape == SoftBodyShape::Cloth) {
        int res = std::clamp(sb.resolution, 22, 28);
        int N = res + 1;
        nodeCoords.resize(N * N);
        nodeMasses.assign(N * N, 1.0f);

        auto idx = [N](int x, int z) { return z * N + x; };
        for (int z = 0; z < N; ++z) {
            for (int x = 0; x < N; ++x) {
                float lx = -0.5f + static_cast<float>(x) / static_cast<float>(res);
                float lz = -0.5f + static_cast<float>(z) / static_cast<float>(res);
                glm::vec3 wp = glm::vec3(worldMat * glm::vec4(lx, 0.0f, lz, 1.0f));
                nodeCoords[idx(x, z)] = btVector3(wp.x, wp.y, wp.z);
            }
        }

        btSoftBody* psb = new btSoftBody(&dynamicsWorld->getWorldInfo(), static_cast<int>(nodeCoords.size()),
                                         nodeCoords.data(), nodeMasses.data());
        std::unordered_set<uint64_t> linkSet;
        auto addLink = [&](int a, int b) {
            if (a == b) return;
            int lo = std::min(a, b), hi = std::max(a, b);
            uint64_t key = (static_cast<uint64_t>(lo) << 24) | static_cast<uint64_t>(hi);
            if (linkSet.insert(key).second) psb->appendLink(lo, hi);
        };

        float invR = 1.0f / static_cast<float>(res);
        for (int z = 0; z < res; ++z) {
            for (int x = 0; x < res; ++x) {
                int a = idx(x, z+1), b = idx(x+1, z+1), c = idx(x+1, z), d = idx(x, z);
                addLink(a, b); addLink(b, c); addLink(c, d); addLink(d, a);
                addLink(a, c); addLink(b, d);
                psb->appendFace(a, b, c);
                psb->appendFace(a, c, d);
                float u0 = x * invR, u1 = (x+1) * invR, v0 = z * invR, v1 = (z+1) * invR;
                sb.surfaceTris.push_back({ a, b, c, {u0,v1}, {u1,v1}, {u1,v0} });
                sb.surfaceTris.push_back({ a, c, d, {u0,v1}, {u1,v0}, {u0,v0} });
            }
        }

        psb->generateBendingConstraints(2);
        float minClothMass = (sb.pinMode >= 3) ? 75.0f : 18.0f;
        psb->setTotalMass(std::max(minClothMass, sb.mass), false);
        if (sb.pinMode == 1) {
            psb->setMass(idx(0, 0), 0.0f);
            psb->setMass(idx(res, 0), 0.0f);
        } else if (sb.pinMode == 2) {
            for (int x = 0; x < N; ++x) psb->setMass(idx(x, 0), 0.0f);
        } else if (sb.pinMode == 3) {
            psb->setMass(idx(0, 0), 0.0f);
            psb->setMass(idx(res, 0), 0.0f);
            psb->setMass(idx(0, res), 0.0f);
            psb->setMass(idx(res, res), 0.0f);
        } else if (sb.pinMode == 4) {
            for (int i = 0; i < N; ++i) {
                psb->setMass(idx(i, 0), 0.0f);
                psb->setMass(idx(i, res), 0.0f);
                psb->setMass(idx(0, i), 0.0f);
                psb->setMass(idx(res, i), 0.0f);
            }
        }
        psb->randomizeConstraints();
        sb.btSoft = psb;
    } else if (sb.shape == SoftBodyShape::Rope) {
        int res = std::clamp(sb.resolution, 22, 40);
        int N = res + 1;
        nodeCoords.resize(N);
        nodeMasses.assign(N, 1.0f);
        for (int i = 0; i < N; ++i) {
            float ly = -static_cast<float>(i) / static_cast<float>(res);
            glm::vec3 wp = glm::vec3(worldMat * glm::vec4(0.0f, ly, 0.0f, 1.0f));
            nodeCoords[i] = btVector3(wp.x, wp.y, wp.z);
        }
        btSoftBody* psb = new btSoftBody(&dynamicsWorld->getWorldInfo(), N, nodeCoords.data(), nodeMasses.data());
        for (int i = 0; i < res; ++i) psb->appendLink(i, i + 1);
        psb->generateBendingConstraints(2);
        psb->setTotalMass(std::max(0.2f, sb.mass), false);
        if (sb.pinMode == 1 || sb.pinMode == 2) psb->setMass(0, 0.0f);
        if (sb.pinMode == 2) psb->setMass(res, 0.0f);
        sb.btSoft = psb;
    }

    if (sb.btSoft) {
        btSoftBody* psb = sb.btSoft;
        psb->setUserIndex(obj.id);
        float stiff = std::clamp(sb.stiffness, 0.01f, 1.0f);
        psb->m_materials[0]->m_kLST = stiff;
        psb->m_materials[0]->m_kAST = stiff;
        psb->m_materials[0]->m_kVST = stiff;
        psb->m_cfg.kDP = std::clamp(sb.damping, 0.0f, 0.8f);
        psb->m_cfg.kDF = std::clamp(sb.friction, 0.0f, 1.0f);
        psb->m_cfg.kCHR = 1.0f;
        psb->m_cfg.kKHR = 1.0f;
        psb->m_cfg.kSHR = 1.0f;
        bool isVol = (sb.shape == SoftBodyShape::JellyCube || sb.shape == SoftBodyShape::JellySphere);
        psb->m_cfg.kMT = isVol ? std::clamp(sb.poseMatch, 0.0f, 1.0f) : 0.0f;
        psb->m_cfg.kVC = isVol ? std::max(0.0f, sb.volumePreserve) : 0.0f;
        psb->m_cfg.kPR = sb.pressure;

        if (sb.shape == SoftBodyShape::Cloth) {
            psb->m_cfg.piterations = 14;
            psb->m_cfg.viterations = 4;
            psb->m_cfg.diterations = 1;
            psb->m_cfg.collisions = btSoftBody::fCollision::SDF_RS |
                                    (sb.selfCollision ? btSoftBody::fCollision::VF_SS : 0);
            if (sb.selfCollision) psb->setSelfCollision(true);
            psb->getCollisionShape()->setMargin((sb.pinMode >= 3) ? 0.17f : 0.10f);
        } else if (isVol) {
            psb->m_cfg.piterations = 6;
            psb->m_cfg.viterations = 2;
            psb->m_cfg.diterations = 1;
            psb->m_cfg.collisions = btSoftBody::fCollision::SDF_RS |
                                    (sb.selfCollision ? btSoftBody::fCollision::VF_SS : 0);
            if (sb.selfCollision) psb->setSelfCollision(true);
            psb->getCollisionShape()->setMargin(0.055f);
        } else {
            // Rope: use pure SDF_RS (1D cluster collisions can hang GJK/EPA against ragdoll capsules)
            psb->m_cfg.piterations = 12;
            psb->m_cfg.viterations = 3;
            psb->m_cfg.diterations = 1;
            psb->m_cfg.collisions = btSoftBody::fCollision::SDF_RS;
            psb->getCollisionShape()->setMargin(0.07f);
        }
        dynamicsWorld->addSoftBody(psb);
        updateSoftBodyRenderMesh(obj);
    }
}

void World::updateSoftBodyRenderMesh(SceneObject& obj) {
    auto& sb = obj.softbody;
    if (!sb.enabled || !sb.btSoft) {
        sb.renderVerts.clear();
        return;
    }
    const btSoftBody* psb = sb.btSoft;
    int nodeCount = psb->m_nodes.size();
    if (nodeCount == 0) return;

    auto nodePos = [&](int i) {
        const btVector3& p = psb->m_nodes[i].m_x;
        return glm::vec3(p.x(), p.y(), p.z());
    };

    if (sb.shape == SoftBodyShape::Rope) {
        sb.renderVerts.clear();
        float r = 0.045f * std::max({ 0.5f, obj.scale.x, obj.scale.z });
        int segs = nodeCount - 1;
        if (segs <= 0) return;
        sb.renderVerts.reserve(segs * 24);
        for (int i = 0; i < segs; ++i) {
            glm::vec3 p0 = nodePos(i);
            glm::vec3 p1 = nodePos(i + 1);
            glm::vec3 seg = p1 - p0;
            float len = glm::length(seg);
            glm::vec3 dir = (len > 1e-4f) ? (seg / len) : glm::vec3(0, -1, 0);
            glm::vec3 refUp = (std::abs(dir.x) < 0.85f) ? glm::vec3(1, 0, 0) : glm::vec3(0, 0, 1);
            glm::vec3 side1 = glm::normalize(glm::cross(dir, refUp)) * r;
            glm::vec3 side2 = glm::normalize(glm::cross(dir, side1)) * r;

            glm::vec3 offsets[4] = { side1, side2, -side1, -side2 };
            float v0 = static_cast<float>(i) / segs;
            float v1 = static_cast<float>(i + 1) / segs;
            for (int s = 0; s < 4; ++s) {
                int sn = (s + 1) & 3;
                glm::vec3 a = p0 + offsets[s], b = p0 + offsets[sn];
                glm::vec3 c = p1 + offsets[sn], d = p1 + offsets[s];
                glm::vec3 nrm = glm::normalize(offsets[s] + offsets[sn]);
                sb.renderVerts.push_back({ a, nrm, { s * 0.25f, v0 } });
                sb.renderVerts.push_back({ c, nrm, { (s + 1) * 0.25f, v1 } });
                sb.renderVerts.push_back({ b, nrm, { (s + 1) * 0.25f, v0 } });
                sb.renderVerts.push_back({ a, nrm, { s * 0.25f, v0 } });
                sb.renderVerts.push_back({ d, nrm, { s * 0.25f, v1 } });
                sb.renderVerts.push_back({ c, nrm, { (s + 1) * 0.25f, v1 } });
            }
        }
        return;
    }

    std::vector<glm::vec3> smoothNormals(nodeCount, glm::vec3(0.0f));
    for (const auto& tri : sb.surfaceTris) {
        if (tri.n0 >= nodeCount || tri.n1 >= nodeCount || tri.n2 >= nodeCount) continue;
        glm::vec3 p0 = nodePos(tri.n0);
        glm::vec3 p1 = nodePos(tri.n1);
        glm::vec3 p2 = nodePos(tri.n2);
        glm::vec3 fn = glm::cross(p1 - p0, p2 - p0);
        smoothNormals[tri.n0] += fn;
        smoothNormals[tri.n1] += fn;
        smoothNormals[tri.n2] += fn;
    }
    for (glm::vec3& n : smoothNormals) {
        float l = glm::length(n);
        n = (l > 1e-6f) ? (n / l) : glm::vec3(0.0f, 1.0f, 0.0f);
    }

    sb.renderVerts.resize(sb.surfaceTris.size() * 3);
    float smoothBlend = (sb.shape == SoftBodyShape::JellyCube) ? 0.90f : 1.0f;
    for (size_t i = 0; i < sb.surfaceTris.size(); ++i) {
        const auto& t = sb.surfaceTris[i];
        glm::vec3 p0 = nodePos(t.n0);
        glm::vec3 p1 = nodePos(t.n1);
        glm::vec3 p2 = nodePos(t.n2);
        glm::vec3 cr = glm::cross(p1 - p0, p2 - p0);
        float cl = glm::length(cr);
        glm::vec3 faceN = (cl > 1e-6f) ? (cr / cl) : glm::vec3(0, 1, 0);

        auto blendN = [&](int ni) {
            if (smoothBlend >= 0.99f) return smoothNormals[ni];
            glm::vec3 bn = glm::mix(faceN, smoothNormals[ni], smoothBlend);
            float l = glm::length(bn);
            return (l > 1e-6f) ? (bn / l) : faceN;
        };

        sb.renderVerts[i * 3 + 0] = { p0, blendN(t.n0), t.uv0 };
        sb.renderVerts[i * 3 + 1] = { p1, blendN(t.n1), t.uv1 };
        sb.renderVerts[i * 3 + 2] = { p2, blendN(t.n2), t.uv2 };
    }
}

SceneObject* World::spawnJelly(const glm::vec3& position, bool sphere, float size) {
    SceneObject* obj = createObject(sphere ? "JellySphere" : "JellyCube",
                                    sphere ? ObjectShape::Sphere : ObjectShape::Box,
                                    position, glm::vec3(std::max(0.3f, size)));
    obj->mesh.albedo = sphere ? glm::vec3(0.18f, 0.90f, 0.42f) : glm::vec3(0.95f, 0.16f, 0.25f);
    obj->mesh.roughness = 0.07f;
    obj->mesh.metallic = 0.02f;
    obj->collider.enabled = false;
    obj->collider.shape = ColliderShape::None;
    enableSoftBody(*obj, sphere ? SoftBodyShape::JellySphere : SoftBodyShape::JellyCube);
    return obj;
}

SceneObject* World::spawnCloth(const glm::vec3& position, bool trampoline) {
    SceneObject* obj = createObject(trampoline ? "PhysicsTrampoline" : "ClothSheet",
                                    ObjectShape::Plane,
                                    position,
                                    glm::vec3(4.0f, 1.0f, 4.0f));
    obj->mesh.albedo = trampoline ? glm::vec3(0.15f, 0.55f, 0.95f) : glm::vec3(0.88f, 0.22f, 0.28f);
    obj->mesh.roughness = 0.55f;
    obj->mesh.metallic = 0.05f;
    if (!trampoline) obj->rotation = glm::vec3(90.0f, 0.0f, 0.0f);
    obj->collider.enabled = false;
    obj->collider.shape = ColliderShape::None;
    enableSoftBody(*obj, SoftBodyShape::Cloth);
    obj->softbody.pinMode = trampoline ? 3 : 2;
    obj->softbody.resolution = trampoline ? 22 : 20;
    obj->softbody.mass = trampoline ? 75.0f : 24.0f;
    obj->softbody.stiffness = trampoline ? 0.94f : 0.80f;
    rebuildSoftBody(*obj);
    return obj;
}

SceneObject* World::spawnRope(const glm::vec3& position, float length) {
    SceneObject* obj = createObject("Rope", ObjectShape::Cylinder, position,
                                    glm::vec3(1.0f, std::max(0.5f, length), 1.0f));
    obj->mesh.albedo = glm::vec3(0.76f, 0.62f, 0.36f);
    obj->mesh.roughness = 0.8f;
    obj->collider.enabled = false;
    obj->collider.shape = ColliderShape::None;
    enableSoftBody(*obj, SoftBodyShape::Rope);
    return obj;
}

void World::explode(const glm::vec3& center, float radius, float force) {
    if (!dynamicsWorld) return;
    float r = std::max(0.5f, radius);
    for (auto& o : objects) {
        if (!o.active) continue;
        if (o.rigidbody.enabled && o.rigidbody.rigidBody && o.rigidbody.mass > 0.0f && !o.rigidbody.isKinematic) {
            btTransform tr = o.rigidbody.rigidBody->getWorldTransform();
            glm::vec3 wp(tr.getOrigin().x(), tr.getOrigin().y(), tr.getOrigin().z());
            glm::vec3 diff = wp - center;
            float dist = glm::length(diff);
            if (dist < r) {
                float falloff = 1.0f - (dist / r);
                glm::vec3 dir = (dist > 0.05f) ? (diff / dist) : glm::vec3(0, 1, 0);
                dir = glm::normalize(dir + glm::vec3(0.0f, 0.45f, 0.0f));
                glm::vec3 imp = dir * (force * falloff * std::min(o.rigidbody.mass, 15.0f));
                o.rigidbody.rigidBody->activate(true);
                o.rigidbody.rigidBody->applyCentralImpulse(btVector3(imp.x, imp.y, imp.z));
                o.rigidbody.rigidBody->applyTorqueImpulse(btVector3(dir.z * force * 0.4f * falloff, 0.0f, -dir.x * force * 0.4f * falloff));
            }
        }
        if (o.softbody.enabled && o.softbody.btSoft) {
            btSoftBody* psb = o.softbody.btSoft;
            bool hit = false;
            for (int i = 0; i < psb->m_nodes.size(); ++i) {
                if (psb->m_nodes[i].m_im <= 0.0f) continue;
                btVector3 np = psb->m_nodes[i].m_x;
                glm::vec3 p(np.x(), np.y(), np.z());
                glm::vec3 diff = p - center;
                float dist = glm::length(diff);
                if (dist < r) {
                    float falloff = 1.0f - (dist / r);
                    glm::vec3 dir = (dist > 0.05f) ? (diff / dist) : glm::vec3(0, 1, 0);
                    dir = glm::normalize(dir + glm::vec3(0.0f, 0.50f, 0.0f));
                    glm::vec3 dv = dir * (force * 0.65f * falloff);
                    psb->addVelocity(btVector3(dv.x, dv.y, dv.z), i);
                    hit = true;
                }
            }
            if (hit) psb->activate(true);
        }
        if (o.character.enabled && o.character.capsuleBody) {
            btTransform tr = o.character.capsuleBody->getWorldTransform();
            glm::vec3 wp(tr.getOrigin().x(), tr.getOrigin().y(), tr.getOrigin().z());
            glm::vec3 diff = wp - center;
            float dist = glm::length(diff);
            if (dist < r) {
                float falloff = 1.0f - (dist / r);
                glm::vec3 dir = (dist > 0.05f) ? (diff / dist) : glm::vec3(0, 1, 0);
                dir = glm::normalize(dir + glm::vec3(0.0f, 0.55f, 0.0f));
                o.character.capsuleBody->activate(true);
                o.character.capsuleBody->applyCentralImpulse(btVector3(dir.x * force * 35.0f * falloff, dir.y * force * 35.0f * falloff, dir.z * force * 35.0f * falloff));
            }
        }
    }
}

void World::applyForceAt(const glm::vec3& worldPoint, const glm::vec3& force, float radius) {
    if (!dynamicsWorld) return;
    float r = std::max(0.2f, radius);
    for (auto& o : objects) {
        if (!o.active) continue;
        if (o.rigidbody.enabled && o.rigidbody.rigidBody && o.rigidbody.mass > 0.0f && !o.rigidbody.isKinematic) {
            btTransform tr = o.rigidbody.rigidBody->getWorldTransform();
            glm::vec3 wp(tr.getOrigin().x(), tr.getOrigin().y(), tr.getOrigin().z());
            float dist = glm::distance(wp, worldPoint);
            if (dist < r) {
                float w = 1.0f - dist / r;
                o.rigidbody.rigidBody->activate(true);
                o.rigidbody.rigidBody->applyCentralImpulse(btVector3(force.x * w, force.y * w, force.z * w));
            }
        }
        if (o.softbody.enabled && o.softbody.btSoft) {
            btSoftBody* psb = o.softbody.btSoft;
            bool hit = false;
            float m = std::max(0.2f, o.softbody.mass);
            for (int i = 0; i < psb->m_nodes.size(); ++i) {
                if (psb->m_nodes[i].m_im <= 0.0f) continue;
                btVector3 np = psb->m_nodes[i].m_x;
                float dist = glm::distance(glm::vec3(np.x(), np.y(), np.z()), worldPoint);
                if (dist < r) {
                    float w = 1.0f - dist / r;
                    psb->addVelocity(btVector3((force.x / m) * w, (force.y / m) * w, (force.z / m) * w), i);
                    hit = true;
                }
            }
            if (hit) psb->activate(true);
        }
    }
}

} // namespace Flux
