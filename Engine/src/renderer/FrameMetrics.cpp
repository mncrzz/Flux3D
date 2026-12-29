#include "renderer/FrameMetrics.h"
#include <glad/glad.h>
#include <algorithm>
namespace Flux {
FrameMetrics* FrameMetrics::active=nullptr;
void FrameMetrics::count(unsigned mode,int n){
    uint64_t triangles=mode==GL_TRIANGLES?n/3:mode==GL_TRIANGLE_STRIP || mode==GL_TRIANGLE_FAN?std::max(n-2,0):0;
    ++current.pass[phase].draws;
    current.pass[phase].triangles+=triangles;
    ++current.total.draws;
    current.total.triangles+=triangles;
}
void submitArrays(unsigned mode,int first,int count){
    if(FrameMetrics::active)FrameMetrics::active->count(mode,count);
    glDrawArrays(mode,first,count);
}
void submitElements(unsigned mode,int count,unsigned type,const void* indices){
    if(FrameMetrics::active)FrameMetrics::active->count(mode,count);
    glDrawElements(mode,count,type,indices);
}
void FrameMetrics::poll(){
    // Never force completion. The last timestamp fences the preceding
    // queries in its slot, independent of how far the GPU is behind.
    for(auto& slot:slots){
        if(!slot.used)continue;
        int available=0;
        glGetQueryObjectiv(slot.query.back(),GL_QUERY_RESULT_AVAILABLE,&available);
        if(!available)continue;
        slot.used=false;
        if(slot.frame.id<=complete.id)continue;
        GLuint64 t0=0,t1=0;
        glGetQueryObjectui64v(slot.query[0],GL_QUERY_RESULT,&t0);
        slot.frame.gpuValid=true;
        for(int p=0;p<NumPhases;p++){
            glGetQueryObjectui64v(slot.query[p+1],GL_QUERY_RESULT,&t1);
            if(t1<t0 || t1-t0>10000000000ull){slot.frame.gpuValid=false;break;}
            slot.frame.pass[p].gpu=float(double(t1-t0)*.000001);
            slot.frame.total.gpu+=slot.frame.pass[p].gpu;
            t0=t1;
        }
        complete=slot.frame;
    }
}
void FrameMetrics::begin(){
    auto now=Clock::now();
    if(!nextId){
        supported=glQueryCounter && glGetQueryObjectui64v;
        if(supported)for(auto& slot:slots)glGenQueries(NumPhases+1,slot.query.data());
        previous=now;
    }
    active=this;
    poll();
    current={};
    current.id=++nextId;
    current.frame=std::chrono::duration<float,std::milli>(now-previous).count();
    previous=start=now;
    phase=Prepare;
    writing=nullptr;
    auto& slot=slots[current.id%latency];
    if(supported && !slot.used){
        writing=&slot;
        glQueryCounter(slot.query[0],GL_TIMESTAMP);
    }
}
void FrameMetrics::mark(Phase next){
    if(phase>=next)return;
    auto t=Clock::now();
    current.pass[phase].cpu=std::chrono::duration<float,std::milli>(t-start).count();
    current.total.cpu+=current.pass[phase].cpu;
    start=t;
    if(writing)for(int i=phase+1;i<=next;i++)glQueryCounter(writing->query[i],GL_TIMESTAMP);
    phase=next;
}
void FrameMetrics::end(){
    mark(NumPhases);
    active=nullptr;
    if(writing){
        writing->frame=current;writing->used=true;writing=nullptr;
    }else if(!supported || !complete.id)complete=current;
}
bool FrameMetrics::sample(unsigned framebuffer,int width,int height){
    constexpr int w=128,h=72;
    constexpr GLsizeiptr bytes=w*h*4;
    if(!glFenceSync || !glClientWaitSync || !glMapBufferRange)return false;
    if(fence){
        GLenum ready=glClientWaitSync(static_cast<GLsync>(fence),0,0);
        if(ready!=GL_ALREADY_SIGNALED && ready!=GL_CONDITION_SATISFIED)return false;
        glDeleteSync(static_cast<GLsync>(fence));fence=nullptr;
        glBindBuffer(GL_PIXEL_PACK_BUFFER,previewPBO);
        auto* p=static_cast<unsigned char*>(glMapBufferRange(GL_PIXEL_PACK_BUFFER,0,bytes,GL_MAP_READ_BIT));
        if(p){
            rgb={};
            for(int i=0;i<w*h;++i)
                for(int c=0;c<3;c++)rgb[c][p[i*4+c]>>2]+=1.f;
            glUnmapBuffer(GL_PIXEL_PACK_BUFFER);
        }
        glBindBuffer(GL_PIXEL_PACK_BUFFER,0);
    }
    int read=0,draw=0;
    glGetIntegerv(GL_READ_FRAMEBUFFER_BINDING,&read);
    glGetIntegerv(GL_DRAW_FRAMEBUFFER_BINDING,&draw);
    if(!previewTarget){
        glGenFramebuffers(1,&previewTarget);
        glBindFramebuffer(GL_DRAW_FRAMEBUFFER,previewTarget);
        glGenRenderbuffers(1,&previewColor);
        glBindRenderbuffer(GL_RENDERBUFFER,previewColor);
        glRenderbufferStorage(GL_RENDERBUFFER,GL_RGBA8,w,h);
        glFramebufferRenderbuffer(GL_DRAW_FRAMEBUFFER,GL_COLOR_ATTACHMENT0,GL_RENDERBUFFER,previewColor);
        glBindRenderbuffer(GL_RENDERBUFFER,0);
        glGenBuffers(1,&previewPBO);
        glBindBuffer(GL_PIXEL_PACK_BUFFER,previewPBO);
        glBufferData(GL_PIXEL_PACK_BUFFER,bytes,nullptr,GL_STREAM_READ);
    }else{
        glBindFramebuffer(GL_DRAW_FRAMEBUFFER,previewTarget);
        glBindBuffer(GL_PIXEL_PACK_BUFFER,previewPBO);
    }
    glBindFramebuffer(GL_READ_FRAMEBUFFER,framebuffer);
    glBlitFramebuffer(0,0,width,height,0,0,w,h,GL_COLOR_BUFFER_BIT,GL_LINEAR);
    glBindFramebuffer(GL_READ_FRAMEBUFFER,previewTarget);
    glReadPixels(0,0,w,h,GL_RGBA,GL_UNSIGNED_BYTE,nullptr);
    fence=glFenceSync(GL_SYNC_GPU_COMMANDS_COMPLETE,0);
    glBindBuffer(GL_PIXEL_PACK_BUFFER,0);
    glBindFramebuffer(GL_READ_FRAMEBUFFER,read);
    glBindFramebuffer(GL_DRAW_FRAMEBUFFER,draw);
    return true;
}
void FrameMetrics::shutdown(){
    if(fence)glDeleteSync(static_cast<GLsync>(fence));
    if(previewTarget)glDeleteFramebuffers(1,&previewTarget);
    if(previewPBO)glDeleteBuffers(1,&previewPBO);
    if(previewColor)glDeleteRenderbuffers(1,&previewColor);
    fence=nullptr;previewTarget=previewPBO=previewColor=0;
    if(active==this)active=nullptr;
    for(auto& slot:slots)if(slot.query[0]){
        glDeleteQueries(NumPhases+1,slot.query.data());slot={};
    }
    nextId=0;complete={};writing=nullptr;
}
} // namespace Flux
