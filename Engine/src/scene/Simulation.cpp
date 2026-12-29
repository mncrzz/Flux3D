#include "scene/World.h"
#include "audio/AudioEngine.h"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <unordered_set>

namespace Flux {
namespace {
using V=glm::vec3;
using Q=glm::quat;
V fromBt(const btVector3& p){return {p.x(),p.y(),p.z()};}
Q fromBt(const btQuaternion& q){return glm::normalize(Q(q.w(),q.x(),q.y(),q.z()));}
btVector3 toBt(V p){return {p.x,p.y,p.z};}
btQuaternion toBt(Q q){return {q.x,q.y,q.z,q.w};}
bool finite(V value){return std::isfinite(value.x)&&std::isfinite(value.y)&&std::isfinite(value.z);}
bool simulated(const SceneObject& item){
    const auto& body=item.rigidbody;
    return body.enabled && body.rigidBody && body.mass>0 && !body.isKinematic;
}
V localScale(glm::mat4 m){
    V size(glm::length(V(m[0])),glm::length(V(m[1])),glm::length(V(m[2])));
    if(glm::determinant(glm::mat3(m))<0)size.x=-size.x;
    return size;
}
struct GroundQuery : btCollisionWorld::ClosestRayResultCallback {
    const btCollisionObject* skip;
    GroundQuery(btVector3 from,btVector3 to,const btCollisionObject* body)
        :ClosestRayResultCallback(from,to),skip(body){}
    bool needsCollision(btBroadphaseProxy* proxy)const override{
        if(!ClosestRayResultCallback::needsCollision(proxy))return false;
        auto* body=static_cast<btCollisionObject*>(proxy->m_clientObject);
        return body && body!=skip && body->hasContactResponse();
    }
};
struct Sweep : btCollisionWorld::ClosestConvexResultCallback{
    const btCollisionObject* skip;
    Sweep(btVector3 a,btVector3 b,const btCollisionObject* self)
        :ClosestConvexResultCallback(a,b),skip(self){}
    bool needsCollision(btBroadphaseProxy* proxy)const override{
        if(!ClosestConvexResultCallback::needsCollision(proxy))return false;
        auto* body=static_cast<btCollisionObject*>(proxy->m_clientObject);
        return body && body!=skip && body->hasContactResponse();
    }
};
}

void World::releaseBody(btRigidBody*& body){
    if(!body)return;
    const int id=body->getUserIndex();
    if(dynamicsWorld){
        auto& sdf=dynamicsWorld->getWorldInfo().m_sparsesdf;
        auto owner=geometry.find(id);
        if(owner!=geometry.end())for(const auto& part:owner->second.shapes)sdf.RemoveReferences(part.get());
        dynamicsWorld->removeRigidBody(body);
    }
    delete body->getMotionState();
    delete body;body=nullptr;
    geometry.erase(id);
}
glm::vec3 World::worldScale(int id)const{
    const auto* o=findById(id);
    if(!o)return V(1);
    if(!o->parentId)return o->scale;
    auto size=localScale(getWorldMatrix(id));
    // The local axes may be mirrored. Keep the signs on the corresponding axes.
    return glm::abs(size)*glm::sign(o->scale*worldScale(o->parentId));
}

void World::setParent(int id,int parent){
    auto* child=findById(id);
    if(!child || child->parentId==parent || id==parent || (parent && (!findById(parent) || isDescendant(parent,id))))return;
    auto parentWorld=getWorldMatrix(parent);
    if(std::abs(glm::determinant(parentWorld))<1.e-10f)return;
    auto local=glm::inverse(parentWorld)*getWorldMatrix(id);
    Q q=glm::inverse(getWorldRotation(parent))*getWorldRotation(id);
    auto scale=localScale(local);
    auto old=child->parentId;
    if(old){
        auto& ids=children[old];
        ids.erase(std::remove(ids.begin(),ids.end(),id),ids.end());
    }
    child->parentId=parent;
    if(parent)children[parent].push_back(id);
    child->usePhysicsRotation=false;
    child->position=V(local[3]);child->rotation=glm::degrees(glm::eulerAngles(glm::normalize(q)));
    child->scale=scale;
    rebuildPhysicsBody(*child);
    updateDescendantsTransforms(id,false);
}

void World::moveBody(SceneObject& item,bool resetVelocity){
    btRigidBody* body=item.character.capsuleBody?item.character.capsuleBody:item.rigidbody.rigidBody;
    if(!body || !dynamicsWorld)return;
    auto pos=getWorldPosition(item.id);
    auto rot=item.character.capsuleBody?Q(1,0,0,0):getWorldRotation(item.id);
    btTransform transform(toBt(rot),toBt(pos));
    body->setCenterOfMassTransform(transform);
    body->setInterpolationWorldTransform(transform);
    if(auto* state=body->getMotionState())state->setWorldTransform(transform);
    if(resetVelocity){
        body->setLinearVelocity({0,0,0});body->setAngularVelocity({0,0,0});body->clearForces();
    }
    item.interpolate=false;
    if(body->getBroadphaseHandle())dynamicsWorld->updateSingleAabb(body);
    body->activate(true);
}

void World::updateDescendantsTransforms(int id,bool fromPhysics){
    auto it=children.find(id);
    if(it==children.end())return;
    for(int child:it->second){
        auto* o=findById(child);
        if(!o || (fromPhysics && (simulated(*o) || o->character.enabled)))continue;
        if(!o->softbody.enabled)o->usePhysicsRotation=false;
        bool exists=o->rigidbody.rigidBody || o->softbody.btSoft || o->character.capsuleBody;
        bool active=automaticMesh(*o) || o->softbody.enabled || o->character.enabled || (o->collider.enabled && o->collider.shape!=ColliderShape::None);
        if(active || exists){
            bool wanted=active && isGloballyActive(child);
            if(wanted!=exists || (wanted && !fromPhysics &&
               (o->softbody.enabled || glm::length(worldScale(child)-o->physicsScale)>.0001f)))rebuildPhysicsBody(*o);
            else if(exists)moveBody(*o,!fromPhysics);
        }
        updateDescendantsTransforms(child,fromPhysics);
    }
}
void World::setObjectActive(SceneObject* o,bool active){
    if(!o || o->active==active)return;
    o->active=active;
    rebuildPhysicsBody(*o);
    updateDescendantsTransforms(o->id,false);
}
void World::setObjectScale(SceneObject* o,const V& size){
    if(!o || !finite(size))return;
    V safe=size;
    for(int k=0;k<3;++k)if(std::abs(safe[k])<.0001f)safe[k]=std::copysign(.0001f,safe[k]);
    if(o->scale==safe)return;
    o->scale=safe;
    rebuildPhysicsBody(*o);
    updateDescendantsTransforms(o->id,false);
}
void World::setObjectPosition(SceneObject* o,const V& pos){
    if(!o || !finite(pos))return;
    auto prev=getWorldPosition(o->id);
    o->position=pos;o->usePhysicsRotation=false;
    if(o->softbody.enabled){
        if(auto* sb=o->softbody.btSoft){
            auto next=getWorldPosition(o->id);
            sb->translate(toBt(next-prev));sb->activate(true);
            o->physicsWorldPos=next;o->usePhysicsRotation=true;
            updateSoftBodyRenderMesh(*o);
        }else rebuildSoftBody(*o);
    }else moveBody(*o);
    updateDescendantsTransforms(o->id,false);
}
void World::setObjectRotation(SceneObject* o,const V& rotation){
    if(!o || !finite(rotation))return;
    o->rotation=rotation;o->usePhysicsRotation=false;
    if(o->softbody.enabled)rebuildSoftBody(*o);
    else moveBody(*o);
    updateDescendantsTransforms(o->id,false);
}

// Render poses are one fixed tick behind the solver, never written back to the world.
glm::mat4 World::getRenderMatrix(int id)const{
    const auto* o=findById(id);
    if(!o)return glm::mat4(1);
    if(o->interpolate && (simulated(*o) || o->character.capsuleBody)){
        const float t=std::clamp(float(accumulator/tickSeconds),0.f,1.f);
        auto p=glm::mix(o->previousPosition,getWorldPosition(id),t);
        auto q=glm::slerp(o->previousRotation,getWorldRotation(id),t);
        return glm::translate(glm::mat4(1),p)*glm::mat4_cast(q)*glm::scale(glm::mat4(1),o->physicsScale);
    }
    if(o->parentId && !o->usePhysicsRotation)return getRenderMatrix(o->parentId)*o->getLocalMatrix();
    return getWorldMatrix(id);
}

bool World::findStandingPosition(V eye,float height,float radius,V& center) const{
    if(!dynamicsWorld || !finite(eye) || height<2*radius || radius<=0)return false;
    btSphereShape clearance(radius);
    for(int attempt=0;attempt<=32;++attempt){
        const float r=attempt==0?0.f:.38f*((attempt-1)/8+1);
        const float angle=(attempt-1)*.78539816f;
        const V point=eye+V(std::sin(angle)*r,.025f,std::cos(angle)*r);
        if(attempt){
            GroundQuery path(toBt(eye),toBt(point),nullptr);
            dynamicsWorld->rayTest(path.m_rayFromWorld,path.m_rayToWorld,path);
            if(path.hasHit())continue;
        }
        GroundQuery hit(toBt(point),toBt(point-V(0,75,0)),nullptr);
        dynamicsWorld->rayTest(hit.m_rayFromWorld,hit.m_rayToWorld,hit);
        if(!hit.hasHit() || hit.m_hitNormalWorld.y()<.68f)continue;
        // Sweep a sphere through the whole standing capsule, rejecting ceilings,
        // walls and deep intersections at either cap. Ignore non-solid triggers.
        const V feet=fromBt(hit.m_hitPointWorld)+V(0,.025f+radius*(1/hit.m_hitNormalWorld.y()-1),0);
        auto bottom=btTransform::getIdentity(),top=bottom;
        bottom.setOrigin(toBt(feet+V(0,radius,0)));
        top.setOrigin(toBt(feet+V(0,height-radius,0)));
        Sweep up(bottom.getOrigin(),top.getOrigin(),nullptr);
        dynamicsWorld->convexSweepTest(&clearance,bottom,top,up);
        if(up.hasHit())continue;
        Sweep down(top.getOrigin(),bottom.getOrigin(),nullptr);
        dynamicsWorld->convexSweepTest(&clearance,top,bottom,down);
        if(down.hasHit())continue;
        center=feet+V(0,height*.5f,0);
        return true;
    }
    return false;
}

void World::stepCharacterControllers(float dt,const V& wish,bool pressed){
    if(dt<=0 || !std::isfinite(dt))return;
    movement=finite(wish)?V(wish.x,0,wish.z):V(0);
    if(glm::length(movement)>1)movement=glm::normalize(movement);
    queuedJump|=pressed && !jumpWasDown;
    jumpWasDown=pressed;
}


void World::stepControllerTick(float h){
    for(auto& obj:objects){
        auto& cc=obj.character;
        auto* body=cc.capsuleBody;
        if(!cc.enabled || !body)continue;
        auto position=body->getWorldTransform().getOrigin();
        V vel=fromBt(body->getLinearVelocity());
        const float radius=cc.radius,half=cc.height*.5f;
        const float cosine=std::cos(glm::radians(std::clamp(cc.slopeLimit,0.f,85.f)));
        // A sphere just inside the capsule foot contacts a ramp at the correct normal,
        // without reporting the capsule itself, trigger volumes or vertical walls.
        const float inset=std::min(.025f,.12f*radius);
        btSphereShape foot(radius-inset);
        auto a=position-btVector3(0,half-radius-.045f,0);
        auto b=a-btVector3(0,.045f+inset+.065f,0);
        Sweep floor(a,b,body);
        auto sweep=[&](btConvexShape& shape,const btVector3& from,const btVector3& to,Sweep& cb){
            auto begin=btTransform::getIdentity(),end=btTransform::getIdentity();
            begin.setOrigin(from);end.setOrigin(to);
            dynamicsWorld->convexSweepTest(&shape,begin,end,cb);
        };
        sweep(foot,a,b,floor);
        bool hasFloor=floor.hasHit() && floor.m_hitNormalWorld.y()>=cosine;
        V platform(0),normal(0,1,0);
        if(hasFloor){
            normal=fromBt(floor.m_hitNormalWorld);
            if(auto* carrier=btRigidBody::upcast(floor.m_hitCollisionObject))
                platform=fromBt(carrier->getVelocityInLocalPoint(floor.m_hitPointWorld-carrier->getCenterOfMassPosition()));
        }
        bool grounded=hasFloor && glm::dot(vel-platform,normal)<1.f;
        if(grounded)cc.graceTime=std::max(h,cc.groundGrace);
        else cc.graceTime=std::max(0.f,cc.graceTime-h);
        if(queuedJump)cc.jumpTime=std::max(h,cc.jumpBuffer);
        else cc.jumpTime=std::max(0.f,cc.jumpTime-h);
        bool jump=cc.jumpTime>0 && cc.graceTime>0;
        bool moving=glm::dot(movement,movement)>1.e-6f;
        V target=movement*cc.moveSpeed;
        if(grounded){
            float len=glm::length(target);
            target-=normal*glm::dot(target,normal);
            if(len>.001f && glm::length(target)>.001f)target*=len/glm::length(target);
            target+=platform;
        }
        float k=grounded?(moving?24.f:25.f):(moving?6.5f:.85f);
        float blend=1.f-std::exp(-k*h);
        vel.x+=(target.x-vel.x)*blend;
        vel.z+=(target.z-vel.z)*blend;
        if(grounded && vel.y<target.y+.48f && vel.y>target.y-1.6f)vel.y=target.y;
        if(jump){
            vel.y=std::max(0.f,platform.y)+cc.jumpForce;
            grounded=false;cc.graceTime=cc.jumpTime=0;
            if(audioEngineRef)audioEngineRef->playSound2D("sounds/jump.wav",.38f,1,false);
        }else if(grounded && moving && cc.stepHeight>.001f){
            // Check the leading edge, then sweep the capsule upward and forward.
            // Only step onto a walkable surface with enough headroom.
            float rise=std::min(cc.stepHeight,half*.8f);
            V ahead=glm::normalize(movement);
            btVector3 footPos=position-btVector3(0,half,0);
            btVector3 offset=toBt(ahead*(radius+.055f+cc.moveSpeed*h));
            auto bottom=footPos+btVector3(0,.04f,0);
            GroundQuery obstacle(bottom,bottom+offset,body);
            dynamicsWorld->rayTest(bottom,bottom+offset,obstacle);
            if(obstacle.hasHit() && obstacle.m_hitNormalWorld.y()<cosine &&
               obstacle.m_collisionObject->isStaticOrKinematicObject()){
                btVector3 high=footPos+offset+btVector3(0,rise+.02f,0),low=footPos+offset;
                GroundQuery top(high,low,body);
                dynamicsWorld->rayTest(high,low,top);
                float y=top.hasHit()?top.m_hitPointWorld.y()-footPos.y():0.f;
                if(y>.035f && y<=rise && top.m_hitNormalWorld.y()>=cosine){
                    auto up=position+btVector3(0,y+.014f,0);
                    Sweep ceiling(position,up,body);
                    auto* capsule=static_cast<btConvexShape*>(body->getCollisionShape());
                    sweep(*capsule,position,up,ceiling);
                    auto forward=up+toBt(ahead*(cc.moveSpeed*h+.02f));
                    Sweep clear(up,forward,body);
                    if(!ceiling.hasHit())sweep(*capsule,up,forward,clear);
                    if(!ceiling.hasHit() && !clear.hasHit()){
                        auto tr=body->getWorldTransform();tr.setOrigin(up);
                        body->setCenterOfMassTransform(tr);dynamicsWorld->updateSingleAabb(body);
                    }
                }
            }
        }
        cc.isGrounded=grounded;
        if(grounded){
            if(!cc.wasGrounded && cc.previousFallSpeed>2.8f && audioEngineRef)
                audioEngineRef->playSound2D("sounds/step.wav",.42f,.88f,false);
            cc.previousFallSpeed=0;
            float lateral=glm::length(glm::vec2(vel.x-platform.x,vel.z-platform.z));
            if(lateral>.55f){
                cc.stepCycle+=h*lateral;
                if(cc.stepCycle>=1.8f){
                    cc.stepCycle-=1.8f;
                    if(audioEngineRef)audioEngineRef->playSound2D("sounds/step.wav",.28f,
                        .95f+float((stats.ticks*17)%11)*.01f,false);
                }
            }
        }else{
            cc.previousFallSpeed=std::max(cc.previousFallSpeed,-vel.y);cc.stepCycle=.9f;
        }
        cc.wasGrounded=grounded;cc.velocity=vel;
        body->setGravity({0,-std::max(0.f,cc.gravity),0});
        body->setLinearVelocity(toBt(vel));body->activate(true);
    }
    queuedJump=false;
}

void World::collectContacts(){
    std::map<std::pair<int,int>,CollisionEvent> active;
    for(int i=0;i<dispatcher->getNumManifolds();++i){
        auto* manifold=dispatcher->getManifoldByIndexInternal(i);
        if(!manifold || !manifold->getNumContacts())continue;
        const auto* a=manifold->getBody0();const auto* b=manifold->getBody1();
        int id=a->getUserIndex(),other=b->getUserIndex();
        if(id<=0 || other<=0 || id==other)continue;
        bool reverse=other<id;
        auto key=std::make_pair(std::min(id,other),std::max(id,other));
        for(int j=0;j<manifold->getNumContacts();++j){
            const auto& pt=manifold->getContactPoint(j);
            if(pt.getDistance()>.0015f)continue;
            auto& e=active[key];
            if(!e.objectA || pt.getAppliedImpulse()>e.impulse){
                e.objectA=key.first;e.objectB=key.second;
                e.trigger=!a->hasContactResponse() || !b->hasContactResponse();
                e.normal=fromBt(pt.m_normalWorldOnB)*(reverse?-1.f:1.f);
                e.point=fromBt((pt.getPositionWorldOnA()+pt.getPositionWorldOnB())*.5f);
                e.impulse=e.trigger?0.f:pt.getAppliedImpulse();
            }
        }
    }
    for(auto& [key,event]:active){
        auto previous=pairs.find(key);
        if(previous==pairs.end()){
            event.phase=CollisionEvent::Enter;
            auto* a=findById(key.first);auto* b=findById(key.second);
            if(audioEngineRef && !event.trigger && event.impulse>3.f && a && b &&
                    !a->character.enabled && !b->character.enabled)
                audioEngineRef->playImpactSound(event.point,event.impulse);
        }else{
            event.phase=CollisionEvent::Stay;
            if(stats.steps>1)continue; // At most one continuous callback per rendered frame.
        }
        recentCollisions.push_back(event);
    }
    for(auto [key,last]:pairs)if(!active.count(key)){
        last.phase=CollisionEvent::Exit;last.impulse=0;
        recentCollisions.push_back(last);
    }
    active.swap(pairs);stats.contacts=int(pairs.size());
}

void World::stepPhysics(float dt){
    using Clock=std::chrono::steady_clock;
    const auto start=Clock::now();
    recentCollisions.clear();stats.steps=0;stats.stepMs=0;
    if(!dynamicsWorld || !std::isfinite(dt) || dt<=0)return;
    constexpr int maxSteps=24;
    constexpr double limit=maxSteps*tickSeconds;
    stats.droppedSeconds+=std::max(0.,double(dt)-limit);
    accumulator+=std::min(double(dt),limit);
    while(accumulator+1.e-9>=tickSeconds && stats.steps<maxSteps){
        ++stats.steps;++stats.ticks;
        for(auto& item:objects){
            auto* b=item.character.capsuleBody?item.character.capsuleBody:simulated(item)?item.rigidbody.rigidBody:nullptr;
            if(!b)continue;
            item.interpolate=true;
            auto& t=b->getWorldTransform();
            item.previousPosition=fromBt(t.getOrigin());
            item.previousRotation=item.character.enabled?getWorldRotation(item.id):fromBt(t.getRotation());
        }
        stepControllerTick(float(tickSeconds));
        // A single owner for time accumulation: Bullet performs exactly one tick.
        dynamicsWorld->stepSimulation(float(tickSeconds),0);
        syncFromPhysics();
        collectContacts();
        accumulator=std::max(0.,accumulator-tickSeconds);
        if(stats.ticks%120==0)dynamicsWorld->getWorldInfo().m_sparsesdf.GarbageCollect();
    }
    stats.bodies=dynamicsWorld->getNumCollisionObjects();
    stats.sleeping=0;stats.shapes=0;
    for(auto& [id,data]:geometry)stats.shapes+=int(data.shapes.size());
    for(int i=0;i<stats.bodies;i++){
        auto* body=dynamicsWorld->getCollisionObjectArray()[i];
        if(!body->isStaticOrKinematicObject() && !body->isActive())++stats.sleeping;
    }
    stats.stepMs=std::chrono::duration<float,std::milli>(Clock::now()-start).count();
}

void World::syncFromPhysics(){
    // Commit all world transforms first. This makes local pose conversion independent
    // of whether a parent appears before or after its child in a scene file.
    for(auto& o:objects){
        if(!simulated(o))continue;
        auto& tr=o.rigidbody.rigidBody->getWorldTransform();
        auto p=fromBt(tr.getOrigin());
        if(!finite(p))continue;
        o.physicsWorldPos=p;o.physicsRotation=glm::mat4_cast(fromBt(tr.getRotation()));
        o.usePhysicsRotation=true;
    }
    for(auto& o:objects){
        if(o.character.enabled && o.character.capsuleBody){
            auto* body=o.character.capsuleBody;
            auto position=fromBt(body->getWorldTransform().getOrigin());
            o.position=o.parentId?V(glm::inverse(getWorldMatrix(o.parentId))*glm::vec4(position,1)):position;
            o.character.velocity=fromBt(body->getLinearVelocity());
            updateDescendantsTransforms(o.id,true);
        }else if(auto* soft=o.softbody.btSoft){
            if(soft->m_nodes.size()){
                V center(0);
                for(int i=0;i<soft->m_nodes.size();++i)center+=fromBt(soft->m_nodes[i].m_x);
                o.physicsWorldPos=center/float(soft->m_nodes.size());o.usePhysicsRotation=true;
            }
            updateSoftBodyRenderMesh(o);
        }else if(simulated(o)){
            auto p=o.physicsWorldPos;
            auto q=glm::quat_cast(o.physicsRotation);
            if(o.parentId){
                p=V(glm::inverse(getWorldMatrix(o.parentId))*glm::vec4(p,1));
                q=glm::inverse(getWorldRotation(o.parentId))*q;
            }
            o.position=p;o.rotation=glm::degrees(glm::eulerAngles(q));
            updateDescendantsTransforms(o.id,true);
        }
    }
}
} // namespace Flux
