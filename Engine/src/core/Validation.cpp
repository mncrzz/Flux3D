#include "core/Engine.h"
#include "core/EditorHost.h"
#include "renderer/RenderSystem.h"
#include "renderer/EnvironmentRenderer.h"
#include "camera.h"
#include <glad/glad.h>
#include "scripting/LuaEngine.h"
#include "project/ProjectManager.h"
#include <iostream>
#include <stdexcept>
#include <sstream>
namespace Flux {
bool EnvironmentRenderer::verifyShadowMotion(World& scratch){
    // Sample the depth texture, not the editor representation. Place a proxy
    // upstream of the scene so the test is independent of the selected camera.
    scratch.clearAllObjects();
    const auto inv=glm::inverse(sunVP);
    auto place=[&](float x){return glm::vec3(inv*glm::vec4(x,.12f,-.89f,1));};
    auto sample=[&](float x){
        float depth=0;
        glReadPixels(int((.5f+.5f*x)*sunMap.w),int(.56f*sunMap.h),1,1,GL_DEPTH_COMPONENT,GL_FLOAT,&depth);
        return depth;
    };
    auto update=[&](){
        owner->updateCasters(scratch,true);
        if(!owner->castersChanged)return false;
        shadow(sunMap,sunVP);
        return true;
    };
    glDisable(GL_SCISSOR_TEST);glDepthMask(GL_TRUE);glDepthFunc(GL_LESS);
    const float a=-.21f,b=.21f;
    auto* sampleObject=scratch.createObject("Shadow test",ObjectShape::Box,place(a));
    bool first=update() && sample(a)<.065f && sample(b)>.08f;
    owner->updateCasters(scratch,true);
    bool cached=!owner->castersChanged;
    scratch.setObjectPosition(sampleObject,place(b));
    bool moved=update() && sample(a)>.08f && sample(b)<.065f;
    scratch.deleteObject(sampleObject->id);
    bool removed=update() && sample(b)>.08f;
    glBindFramebuffer(GL_FRAMEBUFFER,0);
    shadowsDirty=true;
    return first && cached && moved && removed;
}

void Engine::verifyProject(){
    auto check=[](bool pass,const char* note){
        if(!pass)throw std::runtime_error(std::string("Engine test failed: ")+note);
        std::cout<<"[OK] "<<note<<std::endl;
    };
    World test;
    check(test.initialize(),"scratch world");
    test.clearAllObjects();
    auto* box=test.createObject("Sample",ObjectShape::Box,{4,2,1});
    auto id=box->id;
    auto snap=test.captureSnapshot();
    if(editor)check(editor->verifyEditing(test,*renderer,*lua),"coalesced edits, undo, redo, branch and components");
    test.findById(id)->position={1,2,3};
    test.restoreSnapshot(snap);
    check(test.findById(id) && test.getWorldPosition(id)==glm::vec3(4,2,1),"restore pre-play snapshot");
    if(auto* environment=renderer->getEnvironment();environment && environment->library().size()){
        auto library=environment->collisionLibrary();
        test.clearAllObjects();
        test.setPieceLibrary(library);
        auto* group=library->addGroup(test,{1});
        check(group && test.subtreeIds(group->id).size()==3 &&
              test.getObjects().back().position==library->get(1)->center(),"assemble library parts at original positions");
        const auto origin=camera->Position;
        const glm::vec3 down(0,-1,0);
        const auto floor=library->trace(origin,down,100,true);
        const auto* part=world->findById(floor.objectId);
        int solid=0;
        for(const auto& item:world->getObjects()){
            if(item.mesh.shape!=ObjectShape::SetPiece || !item.mesh.enabled ||
                !item.mesh.libraryCollision || item.collider.enabled || item.character.enabled ||
                item.softbody.enabled || !library->solid(item.mesh.part) || !world->isGloballyActive(item.id))continue;
            if(!item.rigidbody.rigidBody)check(false,"missing library collision body");
            ++solid;
        }
        std::cout<<"[Physics] "<<solid<<" static library colliders"<<std::endl;
        if(part && !part->collider.enabled && part->mesh.libraryCollision && part->rigidbody.rigidBody){
            WorldSnapshot sample;
            sample.nextId=world->getNextId();
            const auto& surface=*part;
            sample.objects.push_back(surface);
            int parentId=surface.parentId;
            while(auto* ancestor=world->findById(parentId)){
                SceneObject group;
                group.id=ancestor->id;group.parentId=ancestor->parentId;
                group.collider.enabled=false;
                group.position=ancestor->position;
                group.scale=ancestor->scale;
                group.rotation=ancestor->rotation;
                sample.objects.push_back(group);
                parentId=ancestor->parentId;
            }
            test.restoreSnapshot(sample);
            test.setPieceLibrary(library);
            const auto physics=test.raycast(origin,down,100);
            std::cout<<"[Physics] "<<surface.name<<" at "<<floor.point.y<<" -> "<<physics.point.y<<std::endl;
            check(physics.hit && physics.objectId==surface.id && std::abs(physics.distance-floor.distance)<.005f,
                  "library picking, ray test and mesh agree");
            std::ostringstream obj;
            check(library->writeObj(surface.mesh.part,obj) && obj.str().find("\nf ")!=std::string::npos,
                  "export library geometry to OBJ");
            auto* piece=test.findById(surface.id);
            piece->mesh.libraryCollision=false;
            test.rebuildPhysicsBody(*piece);
            check(!test.raycast(origin,down,100).hit,"library collision toggle");
            piece->mesh.libraryCollision=true;
            piece->position+=glm::vec3(glm::inverse(test.getWorldMatrix(piece->parentId))*glm::vec4(0,-.25f,0,0));
            test.rebuildPhysicsBody(*piece);
            auto shifted=test.raycast(origin,down,100);
            check(shifted.hit && std::abs(shifted.distance-floor.distance-.25f)<.005f,"translated library surface");
            if(floor.normal.y>.9995f && floor.distance>.9f){
                test.setGravity({0,-9.81f,0});
                auto* probe=test.createObject("Drop test",ObjectShape::Box,shifted.point-down*.8f,glm::vec3(.2f));
                test.enablePhysics(*probe,1);
                for(int i=0;i<120;++i)test.stepPhysics(1.f/60.f);
                std::cout<<"[Physics] rest height "<<probe->position.y-shifted.point.y<<std::endl;
                check(std::abs(probe->position.y-shifted.point.y-.1f)<.02f,"dynamic box rests on the library mesh");
            }
        }
    }
    if(auto* env=renderer->getEnvironment())
        check(env->verifyShadowMotion(test),"shared sun depth on add, idle, move and delete");
    std::string err;
    check(renderer->reloadAllShaders(&err),"compile built-in shaders");
    const bool graphs=renderer->verifyMaterials(err);
    if(!graphs)std::cerr<<err<<std::endl;
    check(graphs,"all shader graph nodes, presets, GPU parameter changes and last valid preview");
}
} // namespace Flux
