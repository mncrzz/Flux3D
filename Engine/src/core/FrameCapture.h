#pragma once
#include <string>
#include <glm/glm.hpp>

namespace Flux {
struct LaunchOptions {
    bool benchmark=false,verify=false,sizeRequested=false,customView=false,hub=false;
    int width=1600,height=900,frames=32,textureLimit=16384,windowMode=-1,inspectObject=0;
    int fps=60;
    std::string capture,project,panel,script,scene;
    glm::vec3 eye{};
    float yaw=-90.f,pitch=0.f,fov=55.f;
    void parse(int argc,char** argv);
    bool headless()const{return verify || benchmark || !capture.empty();}
};
class FrameCapture {
public:
    bool record(const LaunchOptions&,int w,int h);
    bool failed=false,screenshot=false;
private:
    int count=0;
    double start=0;
};
} // namespace Flux
