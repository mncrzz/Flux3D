#pragma once
#include <glm/glm.hpp>
#include <glm/gtc/quaternion.hpp>
#include <array>

namespace Flux {
struct HandRig {
    using mat4=glm::mat4;
    struct Input {
        mat4 gun,camera;
        int weapon;
        float trigger,engaged,pump,inspect,reload,feed,shutter;
        bool wasDry;
        float raise,drift;
    };
    void solve(const Input&,std::array<mat4,9>&);
    std::array<mat4,32> bones{};
    mat4 falling{1};
    bool drop=false;
    glm::vec3 droppedOrigin{},droppedSpeed{};
    glm::quat droppedOrientation{};
    int dropIndex=-1;
};
} // namespace Flux
