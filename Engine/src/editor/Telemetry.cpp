#include "editor/Telemetry.h"
#include "editor/GlassLayer.h"
#include "editor/StudioIcons.h"
#include "editor/StudioStyle.h"
#include "renderer/RenderSettings.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <locale>
#include <sstream>
#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <windows.h>
#include <psapi.h>
#ifdef _MSC_VER
#pragma comment(lib,"psapi.lib")
#endif
#elif defined(__linux__)
#include <fstream>
#include <unistd.h>
#endif

namespace Flux::Studio {
namespace {
float residentMiB(){
#ifdef _WIN32
    PROCESS_MEMORY_COUNTERS counters{};
    counters.cb=sizeof(counters);
    if(GetProcessMemoryInfo(GetCurrentProcess(),&counters,sizeof(counters)))
        return float(counters.WorkingSetSize)/1048576.f;
#elif defined(__linux__)
    unsigned long pages,resident;
    if(std::ifstream("/proc/self/statm")>>pages>>resident)
        return float(resident)*float(sysconf(_SC_PAGESIZE))/1048576.f;
#endif
    return 0.f;
}
bool inside(glm::vec2 p,glm::vec2 a,glm::vec2 b){
    return p.x>=a.x && p.y>=a.y && p.x<b.x && p.y<b.y;
}
ImVec2 xy(glm::vec2 p){return {p.x,p.y};}
float widthOf(ImFont* face,float size,const char* text){
    return face->CalcTextSizeA(size,10000,0,text).x;
}
}

void Telemetry::measure(const FrameMetrics::Sample& s){
    // Poll separately from the Performance panel: freezing that panel should
    // never freeze the overlay. Count each resolved graphics sample only once.
    if(s.id>3 && s.id!=measured && s.frame>0 && std::isfinite(s.frame)){
        measured=s.id;
        const float k=1.f-std::exp(-s.frame/220.f);
        frameMs=count?frameMs+(s.frame-frameMs)*k:s.frame;
        samples[head]=s.frame;
        head=(head+1)%unsigned(samples.size());
        count=std::min(count+1,unsigned(samples.size()));
    }
    const double now=ImGui::GetTime();
    if(now>=nextRamQuery){
        ramTarget=residentMiB();
        if(!ramMiB)ramMiB=ramTarget;
        nextRamQuery=now+.5;
    }
    ramMiB=approach(ramMiB,ramTarget,8.f);
}

bool Telemetry::blocks() const{
    if(moving>=0 && ImGui::IsMouseDown(0))return true;
    const auto mouse=ImGui::GetMousePos();
    for(auto& c:cards)if(c.hit && inside({mouse.x,mouse.y},c.min,c.max))return true;
    return false;
}
void Telemetry::reset(){
    for(auto& c:cards)c.position=glm::vec2(-1.f);
    moving=-1;
}
std::string Telemetry::save() const{
    std::ostringstream stream;
    stream.imbue(std::locale::classic());
    for(const auto& c:cards)stream<<c.position.x<<' '<<c.position.y<<' ';
    stream<<int(duringPlay);
    return stream.str();
}
void Telemetry::load(const std::string& value){
    std::istringstream input(value);
    input.imbue(std::locale::classic());
    std::array<glm::vec2,3> parsed{};
    for(auto& p:parsed){
        if(!(input>>p.x>>p.y))return;
        if(!((p.x==-1 && p.y==-1) || (p.x>=0 && p.x<=1 && p.y>=0 && p.y<=1)))return;
    }
    for(int i=0;i<3;i++)cards[i].position=parsed[i];
    input>>duringPlay;
}

void Telemetry::draw(GlassLayer& glassLayer,const FrameMetrics::Sample& sample,const RenderSettings& s,
                     bool env,glm::vec2 origin,glm::ivec2 size,glm::vec3 camera,
                     const glm::vec3* selected,bool playing,const std::string& keys){
    const bool show=!playing || duringPlay;
    const bool visible[]={show && stats,show && modes,show && coordinates};
    for(int i=0;i<3;++i){
        auto& c=cards[i];
        c.alpha=approach(c.alpha,visible[i]?1.f:0.f);
        c.hit=false;
    }
    const auto mousePos=ImGui::GetMousePos();
    const glm::vec2 mouse(mousePos.x,mousePos.y);
    if(!ImGui::IsMouseDown(0) || playing || (moving>=0 && !visible[moving]))moving=-1;
    if(size.x<186 || size.y<108 || !(cards[0].alpha+cards[1].alpha+cards[2].alpha>.002f)){
        moving=-1;return;
    }
    auto* dl=ImGui::GetWindowDrawList();
    const glm::vec2 view(size);
    const float ui=std::clamp(ImGui::GetFontSize()/16.f,.9f,1.35f);
    // At small viewport sizes, stop the default cards crowding one another.
    const float scale=std::max(.8f,std::min(ui,std::min(view.x/544.f,view.y/280.f)));
    const float border=std::round(12*scale),gap=std::round(8*scale);
    const glm::vec2 room=glm::max(view-2*border,glm::vec2(1));
    ImFont* const code=mono?mono:ImGui::GetFont();
    const float small=std::round(14*scale);
    const auto drawText=[&](glm::vec2 point,const char* value,float fontSize,ImU32 color,float opacity,ImFont* font){
        dl->AddText(font,fontSize,xy(glm::round(point)),ImGui::GetColorU32(color,opacity),value);
    };

    // Cull modes that are unavailable on the active rendering path. Diagnostic
    // views bypass the regular post chain in both composite shaders.
    struct Feature {const char* name;bool on;};
    constexpr const char* diagnostics[]={"Lit","Base color","Normals","Roughness","Depth","Occlusion"};
    const bool lit=s.diagnostic==0;
    const Feature features[]={
        {diagnostics[std::clamp(s.diagnostic,0,5)],!lit},
        {env?"TAA":"FXAA",lit && s.fxaaEnabled},
        {"Shadows",lit && s.shadowsEnabled},
        {"SSAO",lit && s.ssaoEnabled && s.ssaoIntensity>0},
        {"Bloom",lit && s.bloom>0},
        {"Volume",lit && s.volumetricEnabled && (!env || s.shadowsEnabled)},
        {"Planar",lit && env && s.planarReflections},
        {"SSR",lit && env && s.screenReflections && s.reflectStrength>0},
        {"Auto EV",lit && env && s.autoExposure},
        {"Lens",lit && env && s.bodyLens},
        {"DOF",lit && s.apertureBlur>0},
        {"Flashlight",lit && env && s.flashlight},
        {"Split view",lit && s.compareGrade},
        {"Grid",lit && s.showEditorGrid && !playing}
    };
    static_assert(IM_ARRAYSIZE(features)<=std::tuple_size<decltype(modeFade)>::value);
    int slots=0;
    for(int i=0;i<IM_ARRAYSIZE(features);i++){
        auto& fade=modeFade[i];
        fade=approach(fade,features[i].on?1.f:0.f,22.f);
        if(fade>.02f)++slots;
    }
    float targetHeight=(16+20*std::max(1,(slots+1)/2))*scale;
    modeHeight=modeHeight?approach(modeHeight,targetHeight):targetHeight;
    if(cards[0].alpha>.002f)measure(sample);

    const float width=std::min(room.x,std::round(208*scale));
    const float statsH=std::round(92*scale);
    // Keep coordinate columns stable through digit changes and sign changes.
    char positions[2][128]{};
    auto format=[&](char* out,glm::vec3 v){
        std::snprintf(out,128,"X %6.2f   Y %6.2f   Z %6.2f",v.x,v.y,v.z);
    };
    format(positions[0],camera);
    if(selected)format(positions[1],*selected);
    const float coordsText=std::max(widthOf(code,small,positions[0]),widthOf(code,small,positions[1]))+24*scale;
    const float keysText=widthOf(code,small,keys.c_str());
    const int keyLines=keys.empty()?0:1+int(std::count(keys.begin(),keys.end(),'\n'));
    const float coordWidth=std::min(room.x,std::ceil((std::max(coordsText,keysText)+24*scale)/4)*4.f);
    const float coordHeight=(16+20*((selected?2:1)+keyLines)+(keyLines?8:0))*scale;
    const glm::vec2 dims[]={{width,statsH},{width,std::round(modeHeight)},{coordWidth,coordHeight}};
    const bool mouseFree=!playing && ImGui::IsWindowHovered() && !ImGui::IsAnyItemActive() &&
                         !ImGui::IsMouseDown(1) && !ImGui::GetDragDropPayload();
    int hovered=-1;
    for(int i=0;i<3;i++){
        auto& card=cards[i];
        if(card.alpha<=.002f)continue;
        glm::vec2 travel=glm::max(room-dims[i],glm::vec2(0));
        glm::vec2 autoOffset=i==2?travel:glm::vec2(0);
        if(i==1)autoOffset.y=std::min(travel.y,(statsH+gap)*std::min(1.f,1.5f*cards[0].alpha));
        if(moving==i && ImGui::IsMousePosValid()){
            const auto travelSafe=glm::max(glm::vec2(1),travel);
            card.position=glm::clamp((mouse-grab-origin-border)/travelSafe,glm::vec2(0),glm::vec2(1));
        }
        glm::vec2 offset=card.position.x<0?autoOffset:card.position*travel;
        offset.y+=(1.f-card.alpha)*(i==2?6.f:-6.f);
        card.min=glm::round(origin+border+offset);
        card.max=card.min+dims[i];
        card.hit=visible[i] && !playing;
        if(card.hit && mouseFree && inside(mouse,card.min,card.max))hovered=i;
    }
    if(hovered>=0 && ImGui::IsMouseClicked(0)){
        moving=hovered;grab=mouse-cards[hovered].min;
    }
    if(hovered>=0 || moving>=0)ImGui::SetMouseCursor(ImGuiMouseCursor_ResizeAll);
    dl->PushClipRect(xy(origin),xy(origin+view),true);
    for(int layer=0;layer<=3;layer++){
        const int i=layer==3?moving:layer;
        if(i<0 || (layer<3 && i==moving))continue;
        auto& card=cards[i];
        const float alpha=card.alpha;
        if(alpha<=.002f)continue;
        card.hover=approach(card.hover,(moving==i || (moving<0 && hovered==i))?1.f:0.f);
        const auto a=card.min,b=card.max;
        glassLayer.panel(dl,xy(a),xy(b),12*scale,alpha,card.hover);
        dl->PushClipRect(xy(a),xy(b),true);
        if(i==0){
            char left[40],right[40];
            const float top=std::round(18*scale);
            if(frameMs>0){
                std::snprintf(left,sizeof(left),"%.0f FPS",1000.f/frameMs);
                std::snprintf(right,sizeof(right),"%.2f ms",frameMs);
            }else{
                std::snprintf(left,sizeof(left),"-- FPS");
                std::snprintf(right,sizeof(right),"-- ms");
            }
            float side=12*scale;
            drawText({a.x+side,a.y+9*scale},left,top,white,alpha,code);
            drawText({b.x-side-widthOf(code,small,right),a.y+12*scale},right,small,white,alpha,code);
            if(count>=2){
                ImVec2 points[72];
                const glm::vec2 p(a.x+side,a.y+32*scale);
                float bottom=a.y+58*scale;
                const float dx=(width-2*side)/(samples.size()-1);
                const float maximum=*std::max_element(samples.begin(),samples.end());
                float range=std::max(1.f,std::min(maximum*1.1f,frameMs*3.f));
                scaleMax=approach(scaleMax,range,9.f);
                auto faint=ImGui::GetColorU32(stroke,alpha);
                dl->AddLine({p.x,bottom},{b.x-side,bottom},faint);
                dl->AddLine({p.x,(bottom+p.y)*.5f},{b.x-side,(bottom+p.y)*.5f},faint);
                for(unsigned j=0;j<count;j++){
                    float v=samples[(head+samples.size()-count+j)%samples.size()];
                    float height=(bottom-p.y)*std::min(v/scaleMax,1.f);
                    points[j]={b.x-side-(count-1-j)*dx,bottom-height};
                }
                dl->AddPolyline(points,int(count),ImGui::GetColorU32(accent,alpha),0,1.5f);
                dl->AddCircleFilled(points[count-1],2*scale,ImGui::GetColorU32(accent,alpha));
            }
            std::snprintf(left,sizeof(left),"%u draws",sample.total.draws);
            if(ramTarget>0)std::snprintf(right,sizeof(right),"RAM %.0f MiB",ramMiB);
            else std::snprintf(right,sizeof(right),"RAM n/a");
            // Wide counters (large scenes or high memory usage) must share a row.
            float available=width-2*side-gap;
            float needed=widthOf(code,small,left)+widthOf(code,small,right);
            float counter=std::floor(small*std::min(1.f,available/needed));
            drawText({a.x+side,b.y-24*scale},left,counter,white,alpha,code);
            drawText({b.x-side-widthOf(code,counter,right),b.y-24*scale},right,counter,white,alpha,code);
        }else if(i==1){
            auto* font=ImGui::GetFont();
            int entry=0;
            for(int j=0;j<IM_ARRAYSIZE(features);j++){
                float t=modeFade[j];
                if(t<=.02f)continue;
                glm::vec2 point=a+glm::vec2(14*scale+(entry%2)*(width*.5f-4*scale),
                                             scale*(18+20*(entry/2)+(1.f-t)*5.f));
                dl->AddCircleFilled(xy(point),2*scale,ImGui::GetColorU32(accent,alpha*t),12);
                drawText({point.x+8*scale,point.y-small*.5f},features[j].name,small,white,alpha*t,font);
                ++entry;
            }
            if(!entry)drawText(a+glm::vec2(12,10)*scale,"Lit",small,label,alpha,font);
        }else{
            for(int row=0;row<(selected?2:1);row++){
                auto point=a+glm::vec2(12,10+20*row)*scale;
                glyph(dl,row?Mark::Box:Mark::Camera,xy(point),16*scale,ImGui::GetColorU32(row?accent:white,alpha));
                float sz=std::min(small,small*std::max(1.f,coordWidth-48*scale)/
                                            std::max(1.f,widthOf(code,small,positions[row])));
                drawText(point+glm::vec2(24,1)*scale,positions[row],std::floor(sz),white,alpha,code);
            }
            if(keyLines){
                const float line=b.y-(12+20*keyLines)*scale;
                dl->AddLine({a.x+12*scale,line},{b.x-12*scale,line},ImGui::GetColorU32(stroke,alpha));
                float sz=std::min(small,small*std::max(1.f,coordWidth-24*scale)/std::max(1.f,keysText));
                drawText({a.x+12*scale,line+8*scale},keys.c_str(),std::floor(sz),label,alpha,code);
            }
        }
        dl->PopClipRect();
    }
    dl->PopClipRect();
}
} // namespace Flux::Studio
