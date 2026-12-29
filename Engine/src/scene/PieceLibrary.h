#pragma once

#include "renderer/EnvironmentFormat.h"
#include <filesystem>
#include <iosfwd>
#include <vector>
#include <string>
#include <array>

namespace Flux {
class World;
struct SceneObject;
struct RaycastHit;
enum class HitSurface;

// The editor and the game use exactly the same mesh data and transforms.
// A range can be instanced, but has exactly one source in the library.
class PieceLibrary {
    using U32 = Environment::U32;
    using Group = Environment::Group;
    using vec3 = glm::vec3;
    using mat4 = glm::mat4;
public:
    struct Part {
        char label[64], category[32];
        vec3 lower, upper;
        U32 inPalette;
        vec3 center() const { return (lower + upper) * .5f; }
    };
    struct Draw : Group {
        int instance = -1;
    };
    struct Instance {
        int id = 0, part = 0;
        mat4 model{1}, inverse{1};
        vec3 tint{1}, lower{}, upper{};
        glm::vec2 tiling{1};
        bool castsShadow = true;
        std::string surface,graph;
    };
    void load(const std::filesystem::path&, const std::vector<Environment::Vertex>&, std::vector<U32>&,
              const std::vector<Group>&, const std::vector<Environment::Material>&, bool editable);
    bool sync(const World&, const std::vector<Group>&);
    RaycastHit trace(vec3 origin, vec3 ray, float distance, bool walking = false, int skip = 0) const;
    SceneObject* spawn(World&, int partId, vec3 bottom) const;
    SceneObject* addGroup(World&,const std::vector<int>& keys) const;
    bool writeObj(int part,std::ostream& out) const;
    const Part* get(int index) const { return index>0 && size_t(index)<parts.size()? &parts[index] : nullptr; }
    const Instance* getInstance(int index) const { return index>=0 ? &instances[index] : nullptr; }
    const std::vector<int>& palette() const { return catalog; }
    template<class Callback> void visitMesh(int part, Callback&& cb) const {
        for (const auto& range : segments)
            if (int(range.part)==part) cb(range.first, range.count, range.group);
    }
    const std::vector<Draw>& batches() const { return draws; }
    size_t size() const { return parts.empty()?0:parts.size()-1; }
    // Physics and picking share the same index stream and cluster bounds.
    bool solid(int part) const {
        if(get(part)) for(const auto& leaf:colliders[part]) if(!leaf.skipWalk)return true;
        return false;
    }
    template<class Callback> void visitSolid(int part,vec3 lo,vec3 hi,Callback&& cb) const {
        if(!get(part))return;
        for(const auto& leaf:colliders[part]){
            if(leaf.skipWalk || glm::any(glm::greaterThan(leaf.lo,hi)) ||
               glm::any(glm::lessThan(leaf.hi,lo)))continue;
            for(U32 i=leaf.first;i<leaf.first+leaf.count;i+=3)
                cb(int(i/3),position[indices[i]],position[indices[i+1]],position[indices[i+2]]);
        }
    }
    bool editedAt(vec3 p) const;
    bool canStand(vec3 foot, float height, float& ground) const;
    unsigned revision() const {return version;}
private:
    struct Segment { U32 first, count, group, part; };
    struct Leaf { vec3 lo, hi; U32 first, count; HitSurface surface; bool skipWalk; };
    struct Change { vec3 lo, hi; };
    std::filesystem::path meshFile;
    std::vector<Part> parts;
    std::vector<int> catalog;
    std::vector<Segment> segments;
    std::vector<vec3> position;
    std::vector<U32> indices;
    std::vector<std::vector<Leaf>> colliders;
    std::vector<Instance> instances;
    std::vector<Draw> draws;
    std::vector<Change> changedBounds;
    unsigned version = 0;
};
} // namespace Flux
