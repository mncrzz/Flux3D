#include "scene/World.h"
#include <algorithm>
#include <limits>
#include <unordered_set>

namespace Flux {
std::vector<int> World::subtreeIds(int root)const{
    if(!findById(root))return {};
    std::vector<int> branch{root};
    for(size_t i=0;i<branch.size();++i){
        auto child=children.find(branch[i]);
        if(child!=children.end())branch.insert(branch.end(),child->second.begin(),child->second.end());
        if(branch.size()>objects.size())return {};
    }
    return branch;
}

// Insertion is shared by duplicating a selection and instantiating a prefab.
// Validate IDs and every parent before assigning IDs or touching the live scene.
SceneObject* World::insertSubtree(std::vector<SceneObject> batch,int parent,bool preserveExternalJoints){
    if(batch.empty() || (parent && !findById(parent)) || nextId<=0 ||
       batch.size()>size_t(std::numeric_limits<int>::max()-nextId))return nullptr;
    const int root=nextId;
    std::unordered_map<int,int> ids;
    std::unordered_map<int,std::vector<int>> tree;
    ids.reserve(batch.size());
    for(size_t i=0;i<batch.size();i++){
        const auto& o=batch[i];
        if(o.id<=0 || !ids.emplace(o.id,root+int(i)).second ||
           !std::isfinite(glm::length(o.position)+glm::length(o.scale)+glm::length(o.rotation)))return nullptr;
        if(i)tree[o.parentId].push_back(o.id);
    }
    if(ids.count(batch[0].parentId))return nullptr;
    std::vector<int> pending{batch.front().id};
    for(size_t i=0;i<pending.size();i++){
        auto child=tree.find(pending[i]);
        if(child!=tree.end())pending.insert(pending.end(),child->second.begin(),child->second.end());
    }
    if(pending.size()!=batch.size())return nullptr;
    for(auto& obj:batch){
        obj.id=ids.at(obj.id);
        obj.parentId=obj.id==root?parent:ids.at(obj.parentId);
        auto link=ids.find(obj.joint.connectedObjectId);
        if(link!=ids.end())obj.joint.connectedObjectId=link->second;
        else if(!preserveExternalJoints)obj.joint.connectedObjectId=0;
    }
    bool previous=restoring;
    restoring=true;
    const size_t start=objects.size();
    if(start+batch.size()>objects.capacity())
        objects.reserve(std::max(start+batch.size(),start+start/2));
    for(auto& obj:batch)addLoadedObject(obj);
    for(size_t i=start;i<objects.size();++i)rebuildPhysicsBody(objects[i]);
    restoring=previous;
    rebuildConstraints();
    return findById(root);
}

SceneObject* World::duplicateObject(int id){
    auto branch=subtreeIds(id);
    if(branch.empty())return nullptr;
    const int parent=findById(id)->parentId;
    std::vector<SceneObject> batch;
    batch.reserve(branch.size());
    for(auto source:branch)batch.push_back(*findById(source));
    batch.front().name+=" Copy";
    return insertSubtree(std::move(batch),parent,true);
}

void World::deleteObject(int id){
    auto branch=subtreeIds(id);
    if(branch.empty())return;
    std::unordered_set<int> removed(branch.begin(),branch.end());
    for(int child:branch){
        auto* obj=findById(child);
        disableSoftBody(*obj);disablePhysics(*obj);disableCharacterController(*obj);
    }
    for(auto& obj:objects){
        if(removed.count(obj.joint.connectedObjectId))obj.joint.connectedObjectId=0;
        if(removed.count(obj.character.grabbedObjectId)){
            obj.character.grabbedObjectId=0;
            obj.character.grabbedSoftNode=-1;
        }
    }
    objects.erase(std::remove_if(objects.begin(),objects.end(),[&](const auto& o){
        return removed.count(o.id)!=0;
    }),objects.end());
    reindex();
}
} // namespace Flux

