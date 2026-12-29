#include "renderer/ViewRig.h"
#include "renderer/FrameMetrics.h"
#include <glad/glad.h>
#include <glm/gtc/matrix_transform.hpp>
#include <algorithm>
#include <cstring>
#include <fstream>
#include <stdexcept>
#include <vector>

namespace Flux {
using namespace glm;
ViewRig::~ViewRig(){
    glDeleteVertexArrays(1,&vao);
    glDeleteBuffers(1,&vbo);
    glDeleteBuffers(1,&ebo);
    glDeleteBuffers(1,&poses);
}

void ViewRig::load(const std::filesystem::path& folder){
    std::vector<float> v;
    std::vector<unsigned> idx;
    auto stream=[&](const std::filesystem::path& file,int first,int end){
        std::ifstream in(file,std::ios::binary);
        if(!in)throw std::runtime_error("Missing mesh "+file.u8string());
        unsigned h[5];
        if(!in.read(reinterpret_cast<char*>(h),sizeof(h)) || std::memcmp(h,"FRIG",4) ||
           h[1]!=1 || !h[2] || !h[3] || h[2]>5000000 || h[3]>16000000 ||
           h[4]!=unsigned(end-first) ||
           !in.read(reinterpret_cast<char*>(&meshes[first]),h[4]*sizeof(Draw)))
            throw std::runtime_error("Invalid rig mesh directory");
        const auto base=unsigned(v.size()/12),offset=unsigned(idx.size());
        v.resize(v.size()+size_t(h[2])*12);
        idx.resize(offset+h[3]);
        if(!in.read(reinterpret_cast<char*>(&v[base*12]),h[2]*48) ||
           !in.read(reinterpret_cast<char*>(&idx[offset]),h[3]*4))
            throw std::runtime_error("Truncated view rig");
        for(unsigned j=offset;j<idx.size();++j) {
            if(idx[j]>=h[2]) throw std::runtime_error("Invalid rig triangle");
            idx[j]+=base;
        }
        for(int i=first;i<end;i++) {
            auto& d=meshes[i];
            if(d.first>h[3] || d.count>h[3]-d.first || d.count%3) throw std::runtime_error("Invalid rig draw range");
            d.first+=offset;
        }
    };
    stream(folder/"Range.frig",0,7);
    stream(folder/"Armory.frig",7,int(meshes.size()));
    const std::string dir="shaders/environment/";
    if(!paint.loadFromFiles("View model",dir+"rig.vert",dir+"rig.frag") ||
       !depth.loadFromFiles("View model shadow",dir+"rig.vert",dir+"rigdepth.frag"))
        throw std::runtime_error(paint.lastError+depth.lastError);
    glGenBuffers(1,&poses);
    glBindBuffer(GL_UNIFORM_BUFFER,poses);
    glBufferData(GL_UNIFORM_BUFFER,sizeof(current)*2,nullptr,GL_STREAM_DRAW);
    glBindBuffer(GL_UNIFORM_BUFFER,0);
    glGenVertexArrays(1,&vao);
    glGenBuffers(1,&vbo);
    glGenBuffers(1,&ebo);
    glBindVertexArray(vao);
    glBindBuffer(GL_ARRAY_BUFFER,vbo);
    glBufferData(GL_ARRAY_BUFFER,v.size()*sizeof(float),v.data(),GL_STATIC_DRAW);
    glBindBuffer(GL_ELEMENT_ARRAY_BUFFER,ebo);
    glBufferData(GL_ELEMENT_ARRAY_BUFFER,idx.size()*4,idx.data(),GL_STATIC_DRAW);
    for(unsigned i=0,offset=0;i<4;i++) {
        unsigned count=i<2?3:i==2?2:4;
        glVertexAttribPointer(i,count,GL_FLOAT,GL_FALSE,48,reinterpret_cast<const void*>(sizeof(float)*offset));
        glEnableVertexAttribArray(i);
        offset+=count;
    }
    glBindVertexArray(0);
}

void ViewRig::hide(){
    visible=false;
    ignition={};
    lastModel=-1;
    hands.dropIndex=-1;
}

void ViewRig::update(const mat4& camera,bool history){
    if(!visible){hide();return;}
    const auto& p=pose;
    const bool reuse=history && lastModel==p.model;
    previous=current;
    lastDrop=hands.falling;
    auto root=translate(camera,p.offset);
    root=rotate(root,radians(p.degrees.y),vec3(0,1,0));
    root=rotate(root,radians(p.degrees.z),vec3(0,0,1));
    root=rotate(root,radians(p.degrees.x),vec3(1,0,0));
    std::array<mat4,9> parts{};
    parts[0]=parts[8]=root;
    parts[1]=translate(root,vec3(0,0,p.model==3?.089f*p.pump:p.slide));
    const vec3 pivot(0,-.032f,-.02f);
    parts[2]=translate(rotate(translate(root,pivot),radians(-14.f*p.trigger),vec3(1,0,0)),-pivot);
    const bool wasDropped=hands.drop;
    hands.solve({root,camera,p.model,p.trigger,1.f,p.pump,p.inspect,p.reload,p.feed,p.slide,
                 p.dry,p.aim,p.drift},parts);
    std::copy(parts.begin(),parts.end(),current.begin());
    std::copy(hands.bones.begin(),hands.bones.end(),current.begin()+parts.size());
    if(!reuse)previous=current;
    if(!reuse || !wasDropped)lastDrop=hands.falling;
    lastModel=p.model;
    ignition=vec4(vec3(root*vec4(0,0,-p.reach,1)),p.flash);
    glBindBuffer(GL_UNIFORM_BUFFER,poses);
    glBufferData(GL_UNIFORM_BUFFER,sizeof(current)*2,nullptr,GL_STREAM_DRAW);
    glBufferSubData(GL_UNIFORM_BUFFER,0,sizeof(current),current.data());
    glBufferSubData(GL_UNIFORM_BUFFER,sizeof(current),sizeof(previous),previous.data());
    glBindBuffer(GL_UNIFORM_BUFFER,0);
}

void ViewRig::draw(Shader& shader)const{
    const auto block=glGetUniformBlockIndex(shader.ID,"PoseBlock");
    if(block==GL_INVALID_INDEX)return;
    glUniformBlockBinding(shader.ID,block,2);
    glBindBufferBase(GL_UNIFORM_BUFFER,2,poses);
    glEnable(GL_DEPTH_TEST);
    glDepthMask(GL_TRUE);
    glDepthFunc(GL_LESS);
    glDisable(GL_CULL_FACE);
    glDisable(GL_BLEND);
    glBindVertexArray(vao);
    shader.setInt("gun",pose.model);
    shader.setBool("looseRound",pose.reload>=.29f && pose.reload<1.17f && pose.feed<.244f);
    auto drawPart=[&](int part){
        shader.setInt("part",part);
        const auto& mesh=meshes[part];
        submitElements(GL_TRIANGLES,mesh.count,GL_UNSIGNED_INT,reinterpret_cast<const void*>(sizeof(unsigned)*mesh.first));
    };
    // Range 0 contains both hands. The three long guns use ranges 7..9.
    if(hands.drop){
        shader.setBool("discardedMagazine",true);
        shader.setMat4("model",hands.falling);
        shader.setMat4("lastModel",lastDrop);
        drawPart(pose.model?6+pose.model:0);
    }
    shader.setBool("discardedMagazine",false);
    drawPart(0);
    if(pose.model)drawPart(6+pose.model);
    glBindVertexArray(0);
}
} // namespace Flux
