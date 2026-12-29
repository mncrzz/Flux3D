#include "renderer/RenderSystem.h"
#include "renderer/EnvironmentRenderer.h"
#include "scene/World.h"
#include <glad/glad.h>
#include <glm/gtc/matrix_transform.hpp>
#include <glm/gtc/type_ptr.hpp>
#include <algorithm>
#include <cmath>
#include <iostream>

namespace Flux {
namespace {
constexpr int PreviewSize=288;
}
void RenderSystem::clearMaterials(){
    for(auto& pair:materialIcons)if(pair.second.texture)glDeleteTextures(1,&pair.second.texture);
    materialIcons.clear();
    materials.clear();
    graphPreview=MaterialProgram{};
    liveMaterial.clear();
    if(previewFBO)glDeleteFramebuffers(1,&previewFBO);
    if(previewTexture)glDeleteTextures(1,&previewTexture);
    if(previewDepth)glDeleteRenderbuffers(1,&previewDepth);
    previewFBO=previewTexture=previewDepth=0;
}
bool RenderSystem::buildMaterial(MaterialProgram& program,MaterialGraph::Code code,std::string& error){
    if(!surfaceShader || !surfaceShader->ID){error="Surface program is unavailable";return false;}
    const auto env=environment?&environment->graphTemplate():nullptr;
    const bool topology=program.code.functions!=code.functions || program.code.body!=code.body;
    std::unique_ptr<Shader> surfaceCandidate,libraryCandidate;
    if(!program.shader || topology || program.base!=surfaceShader->ID){
        surfaceCandidate=std::make_unique<Shader>();
        surfaceCandidate->name="Shader Graph";
        auto fragment=surfaceShader->fragmentSource;
        if(!code.inject(fragment,error) || !surfaceCandidate->compileFromSources(surfaceShader->vertexSource,fragment,&error))
            return false;
    }
    if(env && (!program.environmentShader || topology || program.environmentBase!=env->ID)){
        libraryCandidate=std::make_unique<Shader>();
        libraryCandidate->name="Shader Graph / Library";
        auto fragment=env->fragmentSource;
        auto version=fragment.find('\n');
        if(version==fragment.npos){error="Missing shader version";return false;}
        fragment.insert(version+1,"#define FX_ENV_GRAPH\n");
        if(!code.inject(fragment,error) || !libraryCandidate->compileFromSources(env->vertexSource,fragment,&error))
            return false;
    }
    // Both programs must link before either can become visible in the viewport.
    if(surfaceCandidate){program.shader=std::move(surfaceCandidate);program.base=surfaceShader->ID;}
    if(libraryCandidate){program.environmentShader=std::move(libraryCandidate);program.environmentBase=env->ID;}
    if(!env){program.environmentShader.reset();program.environmentBase=0;}
    program.code=std::move(code);
    program.attempted=true;error.clear();
    return true;
}
bool RenderSystem::previewGraph(const MaterialGraph& graph,std::string& error){
    MaterialGraph::Code code;
    return graph.compile(code,error) && buildMaterial(graphPreview,std::move(code),error);
}
RenderSystem::MaterialProgram* RenderSystem::materialFor(const std::string& file){
    if(file.empty())return nullptr;
    auto& prog=(file==liveMaterial && graphPreview.shader)?graphPreview:materials[file];
    if(!prog.attempted){
        prog.attempted=true;
        MaterialGraph graph;
        MaterialGraph::Code code;
        std::string error;
        if(!MaterialGraph::validFile(file))error="Invalid material name";
        else if(graph.load(settings.assetRoot+"/Materials/"+file,error) && graph.compile(code,error))
            buildMaterial(prog,std::move(code),error);
        if(!error.empty())std::cerr<<"[Material] "<<file<<"  "<<error<<"\n";
    }else if(prog.shader && (prog.base!=surfaceShader->ID ||
            (environment && prog.environmentBase!=environment->graphTemplate().ID) || (!environment && prog.environmentBase))){
        std::string error;
        if(!buildMaterial(prog,prog.code,error)){
            // Keep the last working shader and log once per base shader change.
            prog.base=surfaceShader->ID;
            prog.environmentBase=environment?environment->graphTemplate().ID:0;
            std::cerr<<"[Material] "<<file<<"  "<<error<<"\n";
        }
    }
    return prog.shader?&prog:nullptr;
}
void RenderSystem::bindMaterial(MaterialProgram& m,bool wait,bool onLibrary){
    auto& shader=onLibrary?*m.environmentShader:*m.shader;
    // Texture layers that are compiled out of the environment shader become graph slots.
    constexpr int freeUnits[]={1,2,8,9,10,12,13,14};
    auto& code=m.code;
    static_assert(sizeof(glm::vec3)==3*sizeof(float),"Packed vec3 required for material uploads");
    if(!code.parameters.empty())
        glUniform3fv(shader.location("fxData[0]"),GLsizei(code.parameters.size()),glm::value_ptr(code.parameters[0]));
    for(int i=0;i<int(code.images.size());++i){
        auto tex=getOrLoadTexture2D(settings.assetRoot+"/Textures/"+code.images[i],wait);
        auto name="fxImage"+std::to_string(i);
        int unit=onLibrary?freeUnits[i]:6+i;
        shader.setInt(name,unit);
        shader.setBool(name+"Ready",tex!=0);
        glActiveTexture(GL_TEXTURE0+unit);
        glBindTexture(GL_TEXTURE_2D,tex);
    }
}
unsigned int RenderSystem::renderMaterialPreview(float time,float rotation,bool cube){
    return renderPreview(graphPreview,time,rotation,cube,nullptr);
}
unsigned RenderSystem::materialThumbnail(const std::string& name){
    auto& icon=materialIcons[name];
    if(!icon.dirty)return icon.texture;
    auto* program=materialFor(name);
    if(!program)return 0;
    auto tex=renderPreview(*program,.5f,.5f,false,&icon);
    icon.dirty=pendingAssets()!=0 && !program->code.images.empty();
    return tex;
}
unsigned RenderSystem::renderPreview(MaterialProgram& program,float time,float rotation,bool cube,MaterialIcon* icon){
    if(!program.shader)return 0;
    GLint oldFbo,oldRead,oldView[4],oldProgram,oldVao,oldDepthFn,oldActive,oldRenderbuffer;
    GLfloat oldClear[4];GLboolean oldWrite;
    glGetIntegerv(GL_DRAW_FRAMEBUFFER_BINDING,&oldFbo);
    glGetIntegerv(GL_READ_FRAMEBUFFER_BINDING,&oldRead);
    glGetIntegerv(GL_VIEWPORT,oldView);
    glGetIntegerv(GL_VERTEX_ARRAY_BINDING,&oldVao);
    glGetIntegerv(GL_CURRENT_PROGRAM,&oldProgram);
    glGetIntegerv(GL_RENDERBUFFER_BINDING,&oldRenderbuffer);
    glGetIntegerv(GL_DEPTH_FUNC,&oldDepthFn);
    glGetIntegerv(GL_ACTIVE_TEXTURE,&oldActive);
    glGetFloatv(GL_COLOR_CLEAR_VALUE,oldClear);
    glGetBooleanv(GL_DEPTH_WRITEMASK,&oldWrite);
    auto depth=glIsEnabled(GL_DEPTH_TEST),blend=glIsEnabled(GL_BLEND),cull=glIsEnabled(GL_CULL_FACE),scissor=glIsEnabled(GL_SCISSOR_TEST);
    if(!previewFBO){
        glGenFramebuffers(1,&previewFBO);
        glBindFramebuffer(GL_FRAMEBUFFER,previewFBO);
        glGenRenderbuffers(1,&previewDepth);
        glBindRenderbuffer(GL_RENDERBUFFER,previewDepth);
        glRenderbufferStorage(GL_RENDERBUFFER,GL_DEPTH_COMPONENT24,PreviewSize,PreviewSize);
        glFramebufferRenderbuffer(GL_FRAMEBUFFER,GL_DEPTH_ATTACHMENT,GL_RENDERBUFFER,previewDepth);
        glGenTextures(1,&previewTexture);
        glActiveTexture(GL_TEXTURE0);
        glBindTexture(GL_TEXTURE_2D,previewTexture);
        glTexImage2D(GL_TEXTURE_2D,0,GL_RGBA8,PreviewSize,PreviewSize,0,GL_RGBA,GL_UNSIGNED_BYTE,nullptr);
        glTexParameteri(GL_TEXTURE_2D,GL_TEXTURE_MIN_FILTER,GL_LINEAR_MIPMAP_LINEAR);
        glTexParameteri(GL_TEXTURE_2D,GL_TEXTURE_MAG_FILTER,GL_LINEAR);
        glTexParameteri(GL_TEXTURE_2D,GL_TEXTURE_WRAP_S,GL_CLAMP_TO_EDGE);
        glTexParameteri(GL_TEXTURE_2D,GL_TEXTURE_WRAP_T,GL_CLAMP_TO_EDGE);
        glFramebufferTexture2D(GL_FRAMEBUFFER,GL_COLOR_ATTACHMENT0,GL_TEXTURE_2D,previewTexture,0);
        glBindTexture(GL_TEXTURE_2D,0);
    }
    glBindFramebuffer(GL_FRAMEBUFFER,previewFBO);
    if(icon){
        if(!icon->texture){
            glGenTextures(1,&icon->texture);
            glActiveTexture(GL_TEXTURE0);glBindTexture(GL_TEXTURE_2D,icon->texture);
            glTexImage2D(GL_TEXTURE_2D,0,GL_RGBA8,PreviewSize,PreviewSize,0,GL_RGBA,GL_UNSIGNED_BYTE,nullptr);
            glTexParameteri(GL_TEXTURE_2D,GL_TEXTURE_MIN_FILTER,GL_LINEAR_MIPMAP_LINEAR);
            glTexParameteri(GL_TEXTURE_2D,GL_TEXTURE_MAG_FILTER,GL_LINEAR);
            glBindTexture(GL_TEXTURE_2D,0);
        }
        glFramebufferTexture2D(GL_FRAMEBUFFER,GL_COLOR_ATTACHMENT0,GL_TEXTURE_2D,icon->texture,0);
    }
    glDisable(GL_SCISSOR_TEST);glEnable(GL_DEPTH_TEST);glDisable(GL_BLEND);glDisable(GL_CULL_FACE);
    glDepthMask(GL_TRUE);glDepthFunc(GL_LESS);
    glViewport(0,0,PreviewSize,PreviewSize);
    glClearColor(.114f,.118f,.137f,0.f);
    glClear(GL_COLOR_BUFFER_BIT|GL_DEPTH_BUFFER_BIT);
    auto& shader=*program.shader;
    shader.use();
    glm::vec3 eye(1.05f,.67f,1.81f);
    if(cube)eye*=1.51f;
    shader.setMat4("projection",glm::perspective(glm::radians(29.5f),1.f,.05f,20.f));
    shader.setMat4("view",glm::lookAt(eye,glm::vec3(0),glm::vec3(0,1,0)));
    shader.setMat4("model",glm::rotate(glm::mat4(1),rotation,glm::vec3(0,1,0)));
    shader.setMat4("lightSpaceMatrix",glm::mat4(1));
    shader.setVec3("viewPos",eye);
    shader.setVec3("lightPos",{-2.45f,3.8f,2.4f});
    shader.setVec3("lightColor",{1.f,.975f,.93f});
    shader.setFloat("lightIntensity",3.9f);
    shader.setInt("illumination",2);
    shader.setInt("skyRadiance",5);
    shader.setInt("diagnostic",0);
    shader.setInt("uNumLights",0);
    shader.setBool("materialPreview",true);
    shader.setBool("shadowsEnabled",false);
    shader.setVec3("albedo",glm::vec3(.48f));
    shader.setFloat("uTime",time);
    shader.setVec2("uvTiling",glm::vec2(1.f));
    shader.setBool("packedPbr",false);
    shader.setBool("hasAlbedoMap",false);shader.setBool("hasNormalMap",false);shader.setBool("hasRoughnessMap",false);
    shader.setInt("shadowMap",0);shader.setInt("albedoMap",1);shader.setInt("normalMap",2);shader.setInt("roughnessMap",3);
    bindMaterial(program,false);
    drawPrimitive(cube?ObjectShape::Box:ObjectShape::Sphere);
    shader.setBool("materialPreview",false);
    if(icon)glFramebufferTexture2D(GL_FRAMEBUFFER,GL_COLOR_ATTACHMENT0,GL_TEXTURE_2D,previewTexture,0);
    glBindFramebuffer(GL_DRAW_FRAMEBUFFER,oldFbo);
    glBindFramebuffer(GL_READ_FRAMEBUFFER,oldRead);
    glBindRenderbuffer(GL_RENDERBUFFER,oldRenderbuffer);
    glActiveTexture(GL_TEXTURE0);
    glBindTexture(GL_TEXTURE_2D,icon?icon->texture:previewTexture);
    glGenerateMipmap(GL_TEXTURE_2D);
    glBindTexture(GL_TEXTURE_2D,0);
    glActiveTexture(oldActive);glUseProgram(oldProgram && glIsProgram(oldProgram)?oldProgram:0);glBindVertexArray(oldVao);
    glViewport(oldView[0],oldView[1],oldView[2],oldView[3]);
    glClearColor(oldClear[0],oldClear[1],oldClear[2],oldClear[3]);
    glDepthMask(oldWrite);glDepthFunc(oldDepthFn);
    if(!depth)glDisable(GL_DEPTH_TEST);
    if(blend)glEnable(GL_BLEND);
    if(cull)glEnable(GL_CULL_FACE);
    if(scissor)glEnable(GL_SCISSOR_TEST);
    return icon?icon->texture:previewTexture;
}

bool RenderSystem::verifyMaterials(std::string& error){
    using K=MaterialGraph::Kind;
    for(int i=0;i<MaterialGraph::Presets;i++)if(!previewGraph(MaterialGraph::example(i),error))return false;
    for(int k=1;k<int(K::Count);++k){
        MaterialGraph test;
        int s=test.add(K::Surface,{}),id=test.add(K(k),{});
        test.get(s)->from[0]=id;
        if(K(k)==K::Image)test.get(id)->texture="sample.png";
        if(!previewGraph(test,error))return false;
    }
    auto sample=MaterialGraph::plain({1,.001f,.001f},.6f,.0f,glm::vec3(0));
    if(!previewGraph(sample,error))return false;
    const auto handle=graphPreview.shader->ID;
    auto read=[&](){
        renderMaterialPreview(0,0);
        GLint old;glGetIntegerv(GL_READ_FRAMEBUFFER_BINDING,&old);
        glBindFramebuffer(GL_READ_FRAMEBUFFER,previewFBO);
        unsigned char rgba[4]={};
        glReadPixels(PreviewSize/2,PreviewSize/2,1,1,GL_RGBA,GL_UNSIGNED_BYTE,rgba);
        glBindFramebuffer(GL_READ_FRAMEBUFFER,old);
        return glm::ivec3(rgba[0],rgba[1],rgba[2]);
    };
    auto red=read();
    sample.nodes[1].value[0]={.001f,.001f,1};
    if(!previewGraph(sample,error))return false;
    auto blue=read();
    if(handle!=graphPreview.shader->ID || red.r<red.b+35 || blue.b<blue.r+35){
        error="Changing a color did not update GPU output in place";return false;
    }
    sample.nodes[0].from[1]=100;
    std::string expected;
    if(previewGraph(sample,expected) || read()!=blue){
        error="Invalid material did not preserve the working preview";return false;
    }
    auto status=glGetError();
    if(status!=GL_NO_ERROR){error="OpenGL error in graph test "+std::to_string(status);return false;}
    return true;
}
} // namespace Flux
