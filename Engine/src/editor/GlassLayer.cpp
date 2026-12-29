#include "editor/GlassLayer.h"
#include "editor/StudioStyle.h"
#include "renderer/Shader.h"
#include <glad/glad.h>
#include <imgui_internal.h>

namespace Flux::Studio {
namespace {
constexpr auto vertex=R"GLSL(#version 330 core
out vec2 uv;
void main(){
    uv=vec2((gl_VertexID<<1)&2,gl_VertexID&2);
    gl_Position=vec4(uv*2.-1.,0.,1.);
})GLSL";
constexpr auto fragment=R"GLSL(#version 330 core
in vec2 uv;
uniform sampler2D source;
uniform vec2 stepSize;
out vec4 result;
void main(){
    vec2 v=stepSize;
    // Gaussian taps in pairs using the viewport's bilinear sampler.
    vec3 rgb=texture(source,uv).rgb*.227027;
    rgb+=(texture(source,uv-1.384615*v).rgb+texture(source,uv+1.384615*v).rgb)*.316216;
    rgb+=(texture(source,uv-3.230769*v).rgb+texture(source,uv+3.230769*v).rgb)*.070270;
    result=vec4(rgb,1.);
})GLSL";
}
void GlassLayer::begin(unsigned view,glm::vec2 position,glm::ivec2 size){
    source=view;origin=position;extent=glm::max(glm::vec2(size),glm::vec2(1));drawn=false;
}
void GlassLayer::resolve(){
    if(drawn || !enabled || !source)return;
    drawn=true;
    if(!initialized){
        initialized=true;
        Shader shader;
        if(!shader.compileFromSources(vertex,fragment))return;
        program=shader.ID;shader.ID=0;
        stepLocation=glGetUniformLocation(program,"stepSize");
        sampleLocation=glGetUniformLocation(program,"source");
        glGenFramebuffers(2,fbo);glGenTextures(2,texture);glGenVertexArrays(1,&vao);
    }
    if(!program)return;
    GLint viewport[4],active,tex,fb,array,prev;
    glGetIntegerv(GL_VIEWPORT,viewport);glGetIntegerv(GL_DRAW_FRAMEBUFFER_BINDING,&fb);
    glGetIntegerv(GL_CURRENT_PROGRAM,&prev);glGetIntegerv(GL_VERTEX_ARRAY_BINDING,&array);
    glGetIntegerv(GL_ACTIVE_TEXTURE,&active);glActiveTexture(GL_TEXTURE0);
    glGetIntegerv(GL_TEXTURE_BINDING_2D,&tex);
    bool depth=glIsEnabled(GL_DEPTH_TEST),scissor=glIsEnabled(GL_SCISSOR_TEST),blend=glIsEnabled(GL_BLEND);
    glDisable(GL_DEPTH_TEST);glDisable(GL_SCISSOR_TEST);glDisable(GL_BLEND);
    // Quantise sizes while the user drags a dock splitter. Allocation is bounded even at 4K.
    glm::ivec2 target=glm::clamp(((glm::ivec2(extent)+79)/80)*16,glm::ivec2(32),glm::ivec2(640,384));
    if(target!=dims){
        dims=target;
        for(int i=0;i<2;++i){
            glBindFramebuffer(GL_DRAW_FRAMEBUFFER,fbo[i]);
            glBindTexture(GL_TEXTURE_2D,texture[i]);
            glTexImage2D(GL_TEXTURE_2D,0,GL_RGBA8,dims.x,dims.y,0,GL_RGBA,GL_UNSIGNED_BYTE,nullptr);
            glTexParameteri(GL_TEXTURE_2D,GL_TEXTURE_MIN_FILTER,GL_LINEAR);
            glTexParameteri(GL_TEXTURE_2D,GL_TEXTURE_MAG_FILTER,GL_LINEAR);
            glTexParameteri(GL_TEXTURE_2D,GL_TEXTURE_WRAP_S,GL_CLAMP_TO_EDGE);
            glTexParameteri(GL_TEXTURE_2D,GL_TEXTURE_WRAP_T,GL_CLAMP_TO_EDGE);
            glFramebufferTexture2D(GL_DRAW_FRAMEBUFFER,GL_COLOR_ATTACHMENT0,GL_TEXTURE_2D,texture[i],0);
        }
    }
    glViewport(0,0,dims.x,dims.y);
    glUseProgram(program);glBindVertexArray(vao);
    glUniform1i(sampleLocation,0);
    for(int i=0;i<2;i++){
        glBindFramebuffer(GL_DRAW_FRAMEBUFFER,fbo[i]);
        glBindTexture(GL_TEXTURE_2D,i?texture[0]:source);
        glUniform2f(stepLocation,i?0.f:1.f/dims.x,i?1.f/dims.y:0.f);
        glDrawArrays(GL_TRIANGLES,0,3);
    }
    glBindFramebuffer(GL_DRAW_FRAMEBUFFER,fb);glViewport(viewport[0],viewport[1],viewport[2],viewport[3]);
    glBindVertexArray(array);glUseProgram(prev);
    glBindTexture(GL_TEXTURE_2D,tex);glActiveTexture(active);
    if(blend)glEnable(GL_BLEND);
    if(depth)glEnable(GL_DEPTH_TEST);
    if(scissor)glEnable(GL_SCISSOR_TEST);
}
void GlassLayer::panel(ImDrawList* dl,ImVec2 a,ImVec2 b,float radius,float opacity,float hover){
    if(opacity<.003f || b.x<=a.x || b.y<=a.y)return;
    auto uv=[&](ImVec2 p){return ImVec2((p.x-origin.x)/extent.x,1-(p.y-origin.y)/extent.y);};
    bool overlap=a.x<origin.x+extent.x && b.x>origin.x && a.y<origin.y+extent.y && b.y>origin.y;
    if(overlap)resolve();
    if(overlap && enabled && drawn && program){
        dl->AddImageRounded((ImTextureID)(intptr_t)texture[1],a,b,uv(a),uv(b),
                            IM_COL32(210,218,234,int(255*opacity)),radius);
        dl->AddRectFilled(a,b,ImGui::GetColorU32(glass,opacity),radius);
    }else dl->AddRectFilled(a,b,ImGui::GetColorU32(IM_COL32(20,20,24,248),opacity),radius);
    dl->AddRect(a,b,ImGui::GetColorU32(mix(stroke,IM_COL32(56,189,248,142),hover),opacity),radius);
}
void GlassLayer::floatingPanel(){
    auto* window=ImGui::GetCurrentWindow();
    if(window->DockIsActive || window->Collapsed)return;
    auto r=window->InnerRect;
    auto* dl=window->DrawList;
    dl->PushClipRect(r.Min,r.Max,false);
    float t=ease(window->ID^0x127au,ImGui::IsWindowHovered()?1.f:0.f);
    panel(dl,r.Min,r.Max,12,1,t);
    dl->PopClipRect();
}
void GlassLayer::release(){
    if(!program)return;
    glDeleteProgram(program);glDeleteFramebuffers(2,fbo);glDeleteTextures(2,texture);glDeleteVertexArrays(1,&vao);
    program=0;initialized=false;
}
} // namespace Flux::Studio
