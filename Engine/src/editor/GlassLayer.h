#pragma once
#include <imgui.h>
#include <glm/glm.hpp>

namespace Flux::Studio {
// One low-resolution backdrop shared by every overlapping tool in the frame.
// Owned by the editor; no reads back to the CPU, no changes to the scene pass.
class GlassLayer {
    unsigned program=0,vao=0,fbo[2]{},texture[2]{},source=0;
    int sampleLocation=-1,stepLocation=-1;
    glm::ivec2 dims{};
    bool initialized=false,drawn=false;
    void resolve();
public:
    bool enabled=true;
    glm::vec2 origin{},extent{};
    void begin(unsigned view,glm::vec2 position,glm::ivec2 size);
    void panel(ImDrawList*,ImVec2 a,ImVec2 b,float radius=12,float opacity=1,float hover=0);
    void floatingPanel();
    void release();
};
} // namespace Flux::Studio
