#include "scene/World.h"
#include <iostream>
#include <cmath>
#include <algorithm>
#include <stdexcept>
#include <limits>
using namespace Flux;
using V=glm::vec3;
namespace {
int count=0,failed=0;
void expect(bool pass,const char* label){
    ++count;
    if(!pass){++failed;std::cout<<"FAIL "<<label<<"\n";}
}
bool near(float a,float b,float e=.005f){return std::isfinite(a) && std::abs(a-b)<=e;}
struct Sandbox:World{
    Sandbox(){
        if(!initialize())throw std::runtime_error("Cannot initialize Bullet");
        clearAllObjects();setGravity({0,-9.81f,0});
    }
    int box(V p,V size=V(1),float mass=0,int parent=0){
        auto* o=createObject("Box",ObjectShape::Box,p,size,parent);
        if(mass>0)enablePhysics(*o,mass);
        return o->id;
    }
    int ground(){return box({0,-.5f,0},{80,1,80});}
    void run(int fps,int frames){for(int i=0;i<frames;i++)stepPhysics(1.f/fps);}
};
void transforms(){
    Sandbox w;
    int a=w.box({0,0,0});
    w.spawnDecal({0,.5f,0},{0,1,0},glm::vec2(.1f),{},2.f,glm::vec4(1),a);
    w.setObjectRotation(w.findById(a),{90,0,0});
    auto mark=w.getRenderMatrix(a)*glm::vec4(w.getDecals().front().position,1);
    expect(near(mark.z,.5f) && near(mark.y,0),"attached decal follows the plate hinge");
    w.setObjectRotation(w.findById(a),V(0));
    w.setObjectPosition(w.findById(a),{7,0,0});
    expect(!w.raycast({0,2,0},{0,-1,0},4).hit,"old static collider must be removed after moving");
    expect(w.raycast({7,2,0},{0,-1,0},4).objectId==a,"moved static collider is queryable without a physics tick");
    int root=w.createObject("Parent",ObjectShape::Empty,{0,0,0},V(2))->id;
    int child=w.box({0,1.5f,0},V(1),0,root);
    auto check=w.raycast({0,7,0},{0,-1,0},10);
    expect(check.objectId==child && near(check.point.y,4),"parent scale is part of the child shape");
    auto* o=w.findById(child);
    o->collider.center={0,.25f,0};w.rebuildPhysicsBody(*o);
    check=w.raycast({0,7,0},{0,-1,0},10);
    expect(near(check.point.y,4.5f),"center offset uses local units");
    V old=w.getWorldPosition(child);
    w.setParent(child,0);
    expect(glm::distance(w.getWorldPosition(child),old)<.001f,"reparent preserves world pose");
    w.setParent(child,root);
    w.findById(root)->active=false;w.rebuildPhysicsBody(*w.findById(root));w.updateDescendantsTransforms(root,false);
    expect(!w.raycast({0,7,0},{0,-1,0},6).hit,"inactive parent excludes child colliders");
    w.findById(root)->active=true;w.updateDescendantsTransforms(root,false);
    expect(w.raycast({0,7,0},{0,-1,0},6).objectId==child,"reactivation restores child collisions");
    auto snapshot=w.captureSnapshot();
    std::reverse(snapshot.objects.begin(),snapshot.objects.end());w.restoreSnapshot(snapshot);
    expect(w.raycast({0,7,0},{0,-1,0},6).objectId==child,"restore builds physics after indexing all parents");
    w.deleteObject(root);expect(!w.findById(child),"cascade delete");
}
void motion(){
    float height[4];int i=0;
    for(int fps:{10,30,60,144}){
        Sandbox w;auto id=w.box({0,10,0},V(1),1);
        auto* o=w.findById(id);
        o->rigidbody.linearDamping=0;w.rebuildPhysicsBody(*o);
        w.run(fps,fps);
        height[i++]=w.getWorldPosition(id).y;
        expect(near(o->position.y,w.getWorldPosition(id).y),"local transform follows simulation");
    }
    std::cout<<"Gravity at 10/30/60/144 Hz: ";for(auto h:height)std::cout<<h<<" ";std::cout<<"\n";
    for(auto h:height)expect(near(h,5.095f,.09f),"one second of free fall with no damping");
    expect(std::abs(height[1]-height[3])<.001f,"fixed-step rate independence");
    Sandbox w;w.ground();
    int ids[6];
    for(int j=0;j<6;++j)ids[j]=w.box({0,.51f+1.01f*j,0},V(1),1.f);
    w.run(60,360);
    for(int j=0;j<6;j++){
        auto p=w.getWorldPosition(ids[j]);
        expect(near(p.y,j+.5f,.035f) && std::abs(p.x)<.12f && std::abs(p.z)<.12f,"stable stack");
    }
    auto* top=w.findById(ids[5]);
    expect(!top->rigidbody.rigidBody->isActive(),"resting stack sleeps");
    w.applyImpulse(top,{0,4,0});w.run(60,8);
    expect(w.getWorldPosition(ids[5]).y>5.77f,"impulse wakes sleeping stack");
}
void fast(){
    Sandbox w;w.setGravity({0,0,0});
    w.box({0,0,0},{.03f,5,5});
    auto* o=w.createObject("Fast ball",ObjectShape::Sphere,{-1,0,0},V(.12f));
    w.enablePhysics(*o,.25f);w.applyImpulse(o,{50,0,0});
    w.run(30,4);
    expect(w.getWorldPosition(o->id).x<.02f,"continuous collision with a thin surface");
}
void controller(){
    for(int fps:{30,60,144}){
        Sandbox w;w.ground();
        auto* o=w.createObject("Controller",ObjectShape::Empty,{0,.93f,0},V(1));
        w.enableCharacterController(*o);
        float highest=0;int starts=0;bool rising=false;
        for(int i=0;i<fps*4;i++){
            w.stepCharacterControllers(1.f/fps,{0,0,0},i>=fps/2);
            w.stepPhysics(1.f/fps);
            highest=std::max(highest,w.getWorldPosition(o->id).y);
            bool now=o->character.velocity.y>2;
            if(now && !rising)++starts;
            rising=now;
        }
        std::cout<<"Controller "<<fps<<" Hz: "<<starts<<" jumps, peak "<<highest<<"\n";
        expect(starts==1,"holding jump produces a single jump");
        expect(near(highest,2.074f,.075f),"uses the controller gravity setting");
        expect(o->character.isGrounded,"controller lands");
    }
}
}
static void stability(){
    Sandbox w;w.setGravity({0,0,0});
    auto* a=w.createObject("Trigger",ObjectShape::Box,{0,0,0},{1,1,1});
    auto key=a->id;a->collider.isTrigger=true;
    w.rebuildPhysicsBody(*a);
    int id=w.box({-1.6f,0,0},V(.5f),1);
    auto* b=w.findById(id);
    b->rigidbody.rigidBody->setLinearVelocity({3,0,0});
    int starts=0,stays=0,ends=0;
    for(int frame=0;frame<100;++frame){
        w.stepPhysics(1.f/60);
        for(auto& e:w.getRecentCollisions()){
            if(!e.trigger || e.objectA!=key || e.objectB!=id)continue;
            if(e.phase==CollisionEvent::Enter)starts++;
            if(e.phase==CollisionEvent::Stay)stays++;
            if(e.phase==CollisionEvent::Exit)ends++;
        }
    }
    expect(starts==1 && ends==1 && stays>2,"trigger enter, stay and exit transitions");
    expect(w.getWorldPosition(id).x>2.f,"trigger is nonblocking");
    for(int i=0;i<350;i++){
        b->collider.center=i%2==0?V(0):V(.1f,0,0);
        w.rebuildPhysicsBody(*b);
    }
    w.stepPhysics(.016f);
    expect(w.physicsStats().bodies==2 && w.physicsStats().shapes==3,"no collider leak on repeated editing");
    w.clearAllObjects();
    auto root=w.box({0,0,0},V(2));
    w.setObjectActive(w.findById(root),false);w.run(60,1);
    expect(w.physicsStats().bodies==0 && w.physicsStats().shapes==0,"inactive body releases geometry");
    w.setObjectActive(w.findById(root),true);
    w.run(60,1);
    expect(w.physicsStats().bodies==1 && w.physicsStats().shapes==1,"reactivation produces a single body");
    auto ticks=w.physicsStats().ticks;
    w.stepPhysics(0);w.stepPhysics(-.1f);w.stepPhysics(std::numeric_limits<float>::quiet_NaN());
    expect(w.physicsStats().ticks==ticks && w.getRecentCollisions().empty(),"paused, negative and invalid dt");
    w.stepPhysics(float(World::tickSeconds));
    expect(w.physicsStats().ticks==ticks+1 && w.physicsStats().steps==1,"precise single step");
    w.stepPhysics(3);
    expect(w.physicsStats().steps==24 && w.physicsStats().droppedSeconds>2.7,"bounded catch-up with visible dropped time");
    w.clearAllObjects();w.ground();
    auto small=w.box({1,1,1},V(.5f),1);
    auto* item=w.findById(small);item->rigidbody.gravityScale=0;w.rebuildPhysicsBody(*item);
    w.setGravity({0,-24,0});w.run(60,60);
    expect(near(w.getWorldPosition(small).y,1),"per-body gravity scale survives changing world gravity");
    w.applyImpulse(item,{3,0,0});w.stepPhysics(1.5f/120);
    float shown=w.getRenderMatrix(small)[3].x;
    expect(shown>1 && shown<w.getWorldPosition(small).x,"interpolated render matrix");
    w.setObjectPosition(item,{5,2,1});
    expect(near(w.getRenderMatrix(small)[3].x,5),"teleport discards stale interpolation");
    item->rigidbody.isKinematic=true;w.rebuildPhysicsBody(*item);
    w.setObjectPosition(item,{3,2,1});w.run(60,30);
    expect(near(w.getWorldPosition(small).x,3) && near(w.getWorldPosition(small).y,2),"scripted kinematic pose");
    w.clearAllObjects();w.setGravity({0,-9.81f,0});w.ground();
    auto pid=w.createObject("Parent",ObjectShape::Empty,{0,2,0},V(2))->id;
    auto dyn=w.box({0,1,0},V(1),2,pid);w.run(60,155);
    expect(near(w.getWorldPosition(dyn).y,1.f,.04f) && near(w.findById(dyn)->position.y,-.5f,.03f),"dynamic child pose and scaled shape");
    expect(near(glm::length(V(w.getWorldMatrix(dyn)[0])),2.f),"dynamic child keeps parent size");
}
static void stair(){
    for(float height:{.22f,.75f}){
        Sandbox w;w.ground();w.box({2,height*.5f,0},{2,height,4});
        auto* o=w.createObject("Walker",ObjectShape::Empty,{0,.93f,0},V(1));
        w.enableCharacterController(*o);o->character.moveSpeed=2;
        for(int i=0;i<90;++i){
            w.stepCharacterControllers(1.f/60,{i>14?1.f:0.f,0,0},false);
            w.stepPhysics(1.f/60);
        }
        auto p=w.getWorldPosition(o->id);
        std::cout<<"Step "<<height<<": "<<p.x<<" "<<p.y<<"\n";
        if(height<.3f)expect(p.x>1.5f && near(p.y,.9f+height,.05f),"walk up short step");
        else expect(p.x<.75f,"tall obstacle blocks capsule");
    }
}
static void hierarchy(){
    Sandbox w;
    int parent=w.createObject("Assembly",ObjectShape::Empty,{1,2,-1})->id;
    int a=w.box({1,1,1},V(1),0,parent);
    int b=w.box({3,0,0},V(1),1,a);
    w.findById(b)->joint.connectedObjectId=a;
    w.findById(b)->script.scriptPath="test.lua";
    w.findById(b)->script.started=true;
    auto* copy=w.duplicateObject(parent);
    expect(copy && w.getObjects().size()==6,"duplicate keeps the whole hierarchy");
    if(!copy)return;
    auto clone=copy->id;
    auto tree=w.subtreeIds(clone);
    expect(tree.size()==3 && tree[0]==clone,"subtree rooted at duplicate");
    if(tree.size()!=3)return;
    auto* leaf=w.findById(tree.back());
    expect(leaf->joint.connectedObjectId==tree[1] && leaf->parentId==tree[1],"copy remaps joints and parent");
    expect(leaf->script.scriptPath=="test.lua" && !leaf->script.started,"copy resets script state");
    expect(leaf->rigidbody.rigidBody && leaf->rigidbody.rigidBody!=w.findById(b)->rigidbody.rigidBody,"copy owns fresh Bullet bodies");
    w.setObjectPosition(copy,{4,2,-1});
    expect(near(w.getWorldPosition(leaf->id).x-w.getWorldPosition(b).x,3),"copied assembly moves independently");
    w.deleteObject(0);
    expect(w.getObjects().size()==6,"invalid selection cannot delete the scene");
    w.deleteObject(parent);
    expect(w.getObjects().size()==3 && !w.findById(b) && w.findById(clone),"delete only the requested branch");
    auto snapshot=w.captureSnapshot();
    int next=w.getNextId();
    auto invalid=snapshot.objects;
    invalid[1].parentId=invalid[2].id;
    expect(!w.insertSubtree(invalid,0,false) && w.getNextId()==next,"reject cyclic prefab before insertion");
    invalid[1].id=invalid[0].id;
    expect(!w.insertSubtree(invalid,0,false) && w.getNextId()==next,"reject duplicate prefab IDs");
    auto unordered=snapshot.objects;
    std::swap(unordered[1],unordered[2]);
    auto* restored=w.insertSubtree(unordered,0,false);
    expect(restored && w.subtreeIds(restored->id).size()==3,"child may precede parent in prefab");
    int last=clone;
    for(int i=0;i<78;i++)last=w.createObject("Node",ObjectShape::Empty,V(0),V(1),last)->id;
    w.setParent(clone,last);
    expect(!w.findById(clone)->parentId && w.isDescendant(last,clone),"block reparent cycle beyond depth 64");
    w.setObjectActive(w.findById(clone),false);
    expect(!w.isGloballyActive(last),"activity propagates through deep hierarchy");
}
int main(){
    transforms();motion();fast();controller();stability();stair();hierarchy();
    std::cout<<count-failed<<"/"<<count<<" physics checks passed\n";
    return failed?1:0;
}
