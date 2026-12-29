#pragma once
#include "renderer/HandRig.h"
#include "renderer/Shader.h"
#include <filesystem>

namespace Flux {
class ViewRig {
public:
    struct Pose {
        int model=0;
        glm::vec3 offset{},degrees{};
        float aim=0,trigger=0,pump=0,slide=0,flash=0,reach=0;
        float inspect=-1,reload=-1,feed=0,drift=0;
        bool dry=false;
    };
    ~ViewRig();
    void load(const std::filesystem::path& folder);
    void update(const glm::mat4& camera,bool history);
    void draw(Shader& shader)const;
    void hide();
    Pose pose;
    bool visible=false;
    glm::vec4 ignition{};
    Shader paint,depth;

private:
    struct Draw { unsigned first,count; };
    std::array<Draw,21> meshes{};
    std::array<glm::mat4,41> current{},previous{};
    HandRig hands;
    int lastModel=-1;
    glm::mat4 lastDrop{1};
    unsigned vao=0,vbo=0,ebo=0,poses=0;
};
} // namespace Flux
