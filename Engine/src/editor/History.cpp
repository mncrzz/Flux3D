#include "editor/History.h"
#include "renderer/RenderSystem.h"
#include "scripting/LuaEngine.h"
#include <tuple>

namespace Flux {
namespace {
auto attributes(const MeshComponent& a){
    return std::tie(a.enabled,a.shape,a.part,a.libraryCollision,a.materialOverride,a.modelPath,a.texturePath,
                    a.normalMapPath,a.roughnessMapPath,a.materialGraph,a.uvTiling,a.albedo,a.roughness,
                    a.metallic,a.emissionColor,a.emissionStrength,a.castsShadow);
}
auto attributes(const LightComponent& a){
    return std::tie(a.enabled,a.type,a.color,a.intensity,a.range,a.spotCutoffDeg);
}
auto attributes(const ColliderComponent& a){
    return std::tie(a.enabled,a.shape,a.size,a.radius,a.height,a.center,
                    a.isTrigger,a.isConvex);
}
auto attributes(const RigidbodyComponent& a){
    return std::tie(a.enabled,a.mass,a.friction,a.restitution,a.linearDamping,a.angularDamping,
                    a.gravityScale,a.continuous,a.isKinematic,a.freezeRotationX,a.freezeRotationY,a.freezeRotationZ);
}
auto attributes(const AudioSourceComponent& a){
    return std::tie(a.enabled,a.clipPath,a.volume,a.pitch,a.loop,a.playOnStart,
                    a.is3D,a.minDistance,a.maxDistance);
}
auto attributes(const CameraEffect& a){
    return std::tie(a.type,a.enabled,a.intensity,a.param1,a.param2,a.color);
}
auto attributes(const CameraComponent& a){
    return std::tie(a.enabled,a.isMainCamera,a.orthographic,a.orthoSize,a.fov,a.nearPlane,
                    a.farPlane,a.mouseSensitivity,a.roll,a.smoothFollow,a.shakeIntensity,a.shakeDecay,
                    a.previewInEditor);
}
auto attributes(const CharacterControllerComponent& a){
    return std::tie(a.enabled,a.moveSpeed,a.jumpForce,a.gravity,a.height,a.radius,a.slopeLimit,a.stepHeight,a.groundGrace,a.jumpBuffer,
                    a.canGrab,a.grabRange,a.grabDistance,a.throwForce,a.physicsToolsEnabled);
}
auto attributes(const JointComponent& a){
    return std::tie(a.enabled,a.type,a.connectedObjectId,a.anchor,a.connectedAnchor,a.axis,
                    a.limitLow,a.limitHigh,a.twistLimit,a.disableCollision);
}
auto attributes(const UIElementComponent& a){
    return std::tie(a.enabled,a.type,a.anchor,a.textAlign,a.pos,a.size,
                    a.visible,a.text,a.texturePath,a.fontSize,a.bgColor,a.textColor,
                    a.fillColor,a.borderColor,a.borderWidth,a.cornerRadius,a.value,a.zOrder);
}
auto attributes(const ForceFieldComponent& a){
    return std::tie(a.enabled,a.type,a.strength,a.radius,a.direction,a.affectSoftBodies,
                    a.affectRigidBodies,a.affectCharacter);
}
auto attributes(const SoftBodyComponent& a){
    return std::tie(a.enabled,a.shape,a.resolution,a.mass,a.stiffness,a.poseMatch,
                    a.volumePreserve,a.pressure,a.damping,a.friction,a.opacity,a.sssStrength,
                    a.pinMode,a.selfCollision);
}
auto attributes(const ParticleSystemComponent& a){
    return std::tie(a.enabled,a.maxParticles,a.emissionRate,a.lifetime,a.startColor,a.endColor,
                    a.startSize,a.endSize,a.velocityMin,a.velocityMax,a.gravity,a.loop,
                    a.texturePath);
}
bool simulationChanges(const SceneObject& a,const SceneObject& b){
    return a.active!=b.active || a.scale!=b.scale || a.mesh.shape!=b.mesh.shape || a.mesh.modelPath!=b.mesh.modelPath ||
           a.mesh.libraryCollision!=b.mesh.libraryCollision || a.mesh.part!=b.mesh.part ||
           (a.mesh.shape==ObjectShape::SetPiece && a.mesh.enabled!=b.mesh.enabled) ||
           attributes(a.collider)!=attributes(b.collider) || attributes(a.rigidbody)!=attributes(b.rigidbody) ||
           attributes(a.joint)!=attributes(b.joint) || attributes(a.character)!=attributes(b.character) ||
           attributes(a.softbody)!=attributes(b.softbody);
}
auto attributes(const RenderSettings& a){
    return std::tie(a.bakedLighting,a.planarReflections,a.bodyLens,a.flashlight,a.shutterMs,a.spaceBgColor,
        a.starDensity,a.nebulaIntensity,a.skyMode,a.skyboxFolder,a.shadowsEnabled,
        a.shadowOrthoSize,a.lightNearPlane,a.lightFarPlane,a.volumetricEnabled,a.volumetricSteps,
        a.scatteringG,a.fogDensity,a.volumetricIntensity,a.maxRayDistance,a.fogZoneEnabled,
        a.fogZoneCenter,a.fogZoneRadius,a.fogZoneDensity,a.exposure,a.vignetteStrength,
        a.fisheye,a.chromaticAberration,a.filmGrain,a.starBrightness,a.fxaaEnabled,
        a.ssaoEnabled,a.ssaoRadius,a.ssaoIntensity,a.bloom,a.contrast,a.saturation,a.colorBalance,
        a.autoExposure,a.adaptation,a.focusDistance,a.apertureBlur,a.screenReflections,a.reflectStrength,
        a.sunPower,a.sunTint);
}
}
History::Properties::Properties(const SceneObject& o){
    id=o.id;parentId=o.parentId;name=o.name;active=o.active;
    position=o.position;rotation=o.rotation;scale=o.scale;
    mesh=o.mesh;light=o.light;collider=o.collider;audio=o.audio;ui=o.ui;camera=o.camera;
    rigidbody=o.rigidbody;rigidbody.rigidBody=nullptr;
    joint=o.joint;joint.btConstraint=nullptr;
    character=o.character;character.capsuleBody=nullptr;
    script=o.script;script.started=false;forceField=o.forceField;
    // Do not copy a running emitter's particles or the generated surface of a soft body.
    const auto& p=o.particles;
    particles.enabled=p.enabled;particles.maxParticles=p.maxParticles;
    particles.emissionRate=p.emissionRate;particles.lifetime=p.lifetime;
    particles.startColor=p.startColor;particles.endColor=p.endColor;
    particles.startSize=p.startSize;particles.endSize=p.endSize;
    particles.velocityMin=p.velocityMin;particles.velocityMax=p.velocityMax;
    particles.gravity=p.gravity;particles.loop=p.loop;particles.texturePath=p.texturePath;
    const auto& b=o.softbody;
    softbody={b.enabled,b.shape,b.resolution,b.mass,b.stiffness,b.poseMatch,b.volumePreserve,
              b.pressure,b.damping,b.friction,b.opacity,b.sssStrength,b.pinMode,b.selfCollision};
}
bool History::Properties::changed(const SceneObject& o)const{
    if(name!=o.name || position!=o.position || rotation!=o.rotation || simulationChanges(*this,o) ||
        attributes(mesh)!=attributes(o.mesh) || attributes(light)!=attributes(o.light) ||
        attributes(camera)!=attributes(o.camera) || attributes(forceField)!=attributes(o.forceField) ||
        attributes(audio)!=attributes(o.audio) || attributes(ui)!=attributes(o.ui) ||
        attributes(particles)!=attributes(o.particles) || script.enabled!=o.script.enabled ||
        script.scriptPath!=o.script.scriptPath || camera.effects.size()!=o.camera.effects.size())return true;
    for(size_t i=0;i<camera.effects.size();i++)
        if(attributes(camera.effects[i])!=attributes(o.camera.effects[i]))return true;
    return false;
}
void History::Properties::apply(World& world,SceneObject& o)const{
    bool rebuild=simulationChanges(*this,o);
    if(rebuild){
        world.disablePhysics(o);world.disableCharacterController(o);world.disableSoftBody(o);
        o.collider=collider;o.rigidbody=rigidbody;o.joint=joint;o.character=character;o.softbody=softbody;
    }
    o.name=name;o.active=active;o.light=light;o.mesh=mesh;o.scale=scale;
    o.audio=audio;o.ui=ui;o.camera=camera;o.script=script;o.forceField=forceField;o.particles=particles;
    world.setObjectPosition(&o,position);
    world.setObjectRotation(&o,rotation);
    if(rebuild){
        world.rebuildPhysicsBody(o);
        world.rebuildConstraints();
    }
    world.updateDescendantsTransforms(o.id,false);
}
History::Appearance::Appearance(const World& world,const RenderSettings& s)
    :render(s),lightPos(world.getLightPos()),lightColor(world.getLightColor()),
     gravity(world.getGravity()),intensity(world.getLightIntensity()){}
bool History::Appearance::changed(const World& world,const RenderSettings& s)const{
    return attributes(render)!=attributes(s) || world.getLightPos()!=lightPos ||
           world.getLightColor()!=lightColor || world.getLightIntensity()!=intensity ||
           world.getGravity()!=gravity;
}
void History::Appearance::apply(World& world,RenderSystem& renderer)const{
    auto& s=renderer.getSettings();
    bool reload=render.skyMode==1 && (render.skyboxFolder!=s.skyboxFolder || s.skyMode!=1);
    bool grid=s.showEditorGrid;
    float split=s.comparisonSplit;
    int view=s.diagnostic;
    bool compare=s.compareGrade;
    s=render;s.showEditorGrid=grid;s.diagnostic=view;s.compareGrade=compare;
    s.comparisonSplit=split;
    if(reload)renderer.loadCustomSkybox(s.skyboxFolder);
    world.setLightPos(lightPos);world.setLightColor(lightColor);world.setLightIntensity(intensity);
    if(gravity!=world.getGravity())world.setGravity(gravity);
}
void History::append(Record record,unsigned key){
    if(key && gesture==key && !past.empty() && past.back().index()==record.index()){
        auto* cur=std::get_if<Properties>(&record);
        if(!cur || std::get<Properties>(past.back()).id==cur->id)return;
    }
    gesture=key;
    undoStates.push_back(state);state=++revision;
    future.clear();
    redoStates.clear();
    past.emplace_back(std::move(record));
    size_t snapshots=0;
    for(auto& step:past)snapshots+=std::holds_alternative<WorldSnapshot>(step);
    while(past.size()>160 || snapshots>8) {
        snapshots-=std::holds_alternative<WorldSnapshot>(past.front());
        past.pop_front();
        undoStates.pop_front();
    }
}
void History::edit(Properties before,unsigned key){append(std::move(before),key);}
void History::edit(Appearance before,unsigned key){append(std::move(before),key);}
void History::structural(const World& world){append(world.captureSnapshot(),0);}
void History::clear(){
    past.clear();future.clear();undoStates.clear();redoStates.clear();
    finish();state=saved=++revision;
}
bool History::exchange(World& world,RenderSystem& renderer,LuaEngine& lua,bool redo){
    auto& from=redo?future:past;
    auto& to=redo?past:future;
    if(from.empty())return false;
    auto& entry=from.back();
    if(auto* state=std::get_if<Properties>(&entry)){
        auto* object=world.findById(state->id);
        if(!object)return false;
        to.emplace_back(Properties(*object));
        state->apply(world,*object);
    }else if(auto* style=std::get_if<Appearance>(&entry)){
        to.emplace_back(Appearance(world,renderer.getSettings()));
        style->apply(world,renderer);
    }else{
        to.emplace_back(world.captureSnapshot());
        world.restoreSnapshot(std::get<WorldSnapshot>(entry));
        lua.resetObjectScripts();
    }
    from.pop_back();
    auto& oldIds=redo?redoStates:undoStates;
    auto& newIds=redo?undoStates:redoStates;
    newIds.push_back(state);state=oldIds.back();oldIds.pop_back();
    finish();++revision;
    renderer.resetHistory();
    lua.appendLog(redo?"[Editor] Redo":"[Editor] Undo");
    return true;
}
} // namespace Flux
