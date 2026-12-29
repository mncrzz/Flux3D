#include "core/FrameCapture.h"
#include <glad/glad.h>
#include <GLFW/glfw3.h>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <vector>
#ifdef _MSC_VER
#pragma warning(push)
#pragma warning(disable : 4244 4996)
#endif
#define STB_IMAGE_WRITE_IMPLEMENTATION
#include "stb_image_write.h"
#ifdef _MSC_VER
#pragma warning(pop)
#endif
namespace fs=std::filesystem;
namespace Flux {
void LaunchOptions::parse(int argc,char** argv) {
    for(int i=1;i<argc;++i){
        std::string key=argv[i];
        auto next=[&]()->std::string{
            if(++i>=argc)throw std::invalid_argument("Missing value after "+key);
            return argv[i];
        };
        auto integer=[&](int a,int b){return std::clamp(std::stoi(next()),a,b);};
        auto number=[&](){auto x=std::stof(next());if(!std::isfinite(x))throw std::invalid_argument("Invalid pose");return x;};
        if(key=="--width"){width=integer(480,7680);sizeRequested=true;}
        else if(key=="--height"){height=integer(320,4320);sizeRequested=true;}
        else if(key=="--project")project=next();
        else if(key=="--scene")scene=next();
        else if(key=="--script")script=next();
        else if(key=="--hub")hub=true;
        else if(key=="--fullscreen")windowMode=1;
        else if(key=="--windowed")windowMode=0;
        else if(key=="--normal-boot")continue;
        else if(key=="--benchmark")benchmark=true;
        else if(key=="--verify")verify=true;
        else if(key=="--texture-cap")textureLimit=integer(256,16384);
        else if(key=="--frames")frames=integer(1,36000);
        else if(key=="--fps")fps=integer(1,240);
        else if(key=="--panel")panel=next();
        else if(key=="--select")inspectObject=integer(0,2000000000);
        else if(key=="--capture")capture=next();
        else if(key=="--pose"){
            eye={number(),number(),number()};
            yaw=number();pitch=std::clamp(number(),-89.f,89.f);fov=std::clamp(number(),15.f,115.f);
            customView=true;
        }else if(fs::u8path(key).extension()==".fluxproj")project=fs::u8path(key).parent_path().u8string();
        else throw std::invalid_argument("Unknown switch "+key);
    }
    if(!project.empty() && fs::u8path(project).extension()==".fluxproj")
        project=fs::u8path(project).parent_path().u8string();
}
bool FrameCapture::record(const LaunchOptions& opt,int w,int h){
    constexpr int warmup=24;
    if(opt.headless()){
        ++count;
        if(opt.benchmark && count==warmup){glFinish();start=glfwGetTime();}
        if(count<opt.frames+(opt.benchmark?warmup:0))return false;
        glFinish();
        if(opt.benchmark){
            double t=std::max(.000001,glfwGetTime()-start);
            std::cout<<w<<" x "<<h<<" / "<<opt.frames<<" measured frames / "
                     <<opt.frames/t<<" FPS / "<<1000.*t/opt.frames<<" ms\n";
        }
    }
    if(!opt.capture.empty() || screenshot){
        using namespace std::chrono;
        fs::path file=fs::u8path(opt.capture);
        if(screenshot){
            auto stamp=duration_cast<milliseconds>(system_clock::now().time_since_epoch()).count();
            file=fs::path("Screenshots")/("Flux-"+std::to_string(stamp)+".png");screenshot=false;
        }
        if(file.has_parent_path())fs::create_directories(file.parent_path());
        std::vector<unsigned char> data(size_t(w)*h*3);
        glPixelStorei(GL_PACK_ALIGNMENT,1);
        glReadPixels(0,0,w,h,GL_RGB,GL_UNSIGNED_BYTE,data.data());
        glPixelStorei(GL_PACK_ALIGNMENT,4);
        int n=0;
        auto raw=stbi_write_png_to_mem(data.data()+size_t(h-1)*w*3,-w*3,w,h,3,&n);
        if(raw && n>0){
            std::ofstream out(file,std::ios::binary);
            if(!out.write(reinterpret_cast<const char*>(raw),n).flush())failed=true;
            std::free(raw);
        }else failed=true;
        std::cout<<(failed?"Capture failed ":"Captured ")<<file.u8string()<<" ["<<w<<" x "<<h<<"]"<<std::endl;
    }
    for(GLenum err=glGetError();err!=GL_NO_ERROR;err=glGetError()){
        std::cerr<<"GL error 0x"<<std::hex<<err<<std::dec<<std::endl;failed=true;
    }
    return opt.headless();
}
} // namespace Flux
