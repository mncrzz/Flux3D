#pragma once
#include <imgui.h>
#include <cmath>
#include <initializer_list>
namespace Flux::Studio {
enum class Mark {Logo,Undo,Redo,Move,Rotate,Scale,Snap,Grid,Play,Stop,Pause,Next,Save,Build,Layout,
    Camera,Sun,Fog,Folder,Box,Light,Person,Chevron,Maximize,Minimize,Eye,Orbit,Search,Tools,
    Speed,New,Focus,List,Close,Check,Pin,Reload,Expand,Code,Audio,Document,Material,Cross};
inline void glyph(ImDrawList* dl,Mark m,ImVec2 origin,float size,ImU32 c){
    float k=size/20.f;
    float w=1.5f;
    auto p=[&](float x,float y){return ImVec2(origin.x+k*x,origin.y+k*y);};
    auto l=[&](float x,float y,float a,float b){dl->AddLine(p(x,y),p(a,b),c,w);};
    auto dot=[&](float x,float y,float r){dl->AddCircleFilled(p(x,y),k*r,c,16);};
    auto circle=[&](float x,float y,float r){dl->AddCircle(p(x,y),k*r,c,24,w);};
    auto tile=[&](float x,float y,float a,float b,float r=1){dl->AddRectFilled(p(x,y),p(a,b),c,k*r);};
    auto rect=[&](float x,float y,float a,float b,float r=2){dl->AddRect(p(x,y),p(a,b),c,r*k,0,w);};
    auto tri=[&](float x,float y,float a,float b,float v,float u){dl->AddTriangleFilled(p(x,y),p(a,b),p(v,u),c);};
    switch(m){
    case Mark::Logo:
        dl->AddQuadFilled(p(5,1),p(20,1),p(17,5.5f),p(2,5.5f),c);
        dl->AddQuadFilled(p(2,8),p(15.5f,8),p(12.5f,12.5f),p(2,12.5f),c);
        tri(2,15,8.5f,15,2,20);break;
    case Mark::Undo:case Mark::Redo:{
        bool redo=m==Mark::Redo;
        auto v=[&](float a){return redo?20-a:a;};
        l(v(3),8,v(8),3);l(v(3),8,v(8),13);l(v(3),8,v(11),8);
        dl->AddBezierCubic(p(v(11),8),p(v(17),8),p(v(17),12),p(v(17),16),c,w);break;
    }
    case Mark::Move:
        l(10,2,10,18);l(2,10,18,10);l(2,10,5,7);l(2,10,5,13);
        l(18,10,15,7);l(18,10,15,13);l(10,2,7,5);l(10,2,13,5);
        l(10,18,7,15);l(10,18,13,15);break;
    case Mark::Rotate:case Mark::Reload:
        dl->PathArcTo(p(10,10),7.3f*k,-2.62f,2.38f,26);dl->PathStroke(c,0,w);
        l(3,2,3,7);l(3,7,8,7);if(m==Mark::Rotate)dot(10,10,1.6f);break;
    case Mark::Scale:
        rect(2.5f,9,11,17.5f,1);l(7.5f,12.5f,17,3);l(11,3,17,3);l(17,3,17,9);break;
    case Mark::Snap:
        l(4,3,4,11);l(16,3,16,11);
        dl->PathArcTo(p(10,11),6*k,0,3.142f,20);dl->PathStroke(c,0,3*k);
        tile(2.3f,2.2f,5.7f,6,.2f);tile(14.3f,2.2f,17.7f,6,.2f);break;
    case Mark::Grid:
        rect(2,2,18,18);l(7.3f,2,7.3f,18);l(12.6f,2,12.6f,18);
        l(2,7.3f,18,7.3f);l(2,12.6f,18,12.6f);break;
    case Mark::Play:tri(5,2,18,10,5,18);break;
    case Mark::Stop:tile(4,4,16,16);break;
    case Mark::Pause:tile(4,3,8,17);tile(12,3,16,17);break;
    case Mark::Next:tri(3,3,14,10,3,17);tile(15,3,17,17);break;
    case Mark::Save:
        rect(3,2,17,18);rect(6,2,13,7,0);rect(6,11,14,18,0);break;
    case Mark::Build:case Mark::Box:
        l(10,1,18,5);l(18,5,18,14);l(18,14,10,19);l(10,19,2,14);
        l(2,14,2,5);l(2,5,10,1);l(2,5,10,10);l(10,10,18,5);l(10,10,10,19);
        if(m==Mark::Build)l(6,3,14,7.5f);break;
    case Mark::Layout:rect(1.5f,3,18.5f,17);l(6,3,6,17);l(14,3,14,17);l(6,13,14,13);break;
    case Mark::Camera:rect(2,5,13,15);l(13,8,18,5);l(18,5,18,15);l(18,15,13,12);break;
    case Mark::Sun:
        circle(10,10,4.1f);for(int i=0;i<8;i++){float a=.785398f*i;
            l(10+6.6f*std::cos(a),10+6.6f*std::sin(a),10+9*std::cos(a),10+9*std::sin(a));}break;
    case Mark::Fog:l(2,6,17,6);l(6,10,19,10);l(1,14,15,14);break;
    case Mark::Folder:tile(1,3,9,9,1.5f);tile(1,5,19,17,1.75f);
        dl->AddLine(p(2,8),p(18,8),IM_COL32(15,22,32,55),k*1.35f);break;
    case Mark::Light:circle(10,7,5.8f);l(7,15,13,15);l(8,18,12,18);break;
    case Mark::Person:circle(10,6,4);dl->PathArcTo(p(10,18),7*k,3.142f,6.284f,14);dl->PathStroke(c,0,w);break;
    case Mark::Chevron:l(6,8,10,12);l(10,12,14,8);break;
    case Mark::Maximize:case Mark::Minimize:case Mark::Focus:
        for(int i:{-1,1})for(int j:{-1,1}){
            float a=m==Mark::Minimize?3.f:8.f,b=11.f-a;
            l(10+a*i,10+a*j,10+b*i,10+a*j);l(10+a*i,10+a*j,10+a*i,10+b*j);
        }if(m==Mark::Focus)dot(10,10,2.7f);break;
    case Mark::Eye:
        dl->AddBezierCubic(p(1,10),p(6,2),p(14,2),p(19,10),c,w);
        dl->AddBezierCubic(p(1,10),p(6,18),p(14,18),p(19,10),c,w);dot(10,10,2.6f);break;
    case Mark::Pin:
        l(6,2,14,2);l(7,2,7,8);l(13,2,13,8);l(7,8,4,12);l(13,8,16,12);
        l(4,12,16,12);l(10,12,10,18);break;
    case Mark::Orbit:circle(10,10,5);
        dl->AddBezierCubic(p(7,10),p(-12,27),p(32,-7),p(13,10),c,w);dot(16,3,1.4f);break;
    case Mark::Material:circle(10,10,8);
        dl->AddBezierCubic(p(4,14),p(10,17),p(15,12),p(15,6),c,w);break;
    case Mark::Search:circle(8,8,5.7f);l(12,12,18,18);break;
    case Mark::Speed:l(2,16,6,9);l(6,9,10,13);l(10,13,16,4);l(16,4,18,8);break;
    case Mark::New:l(3,10,17,10);l(10,3,10,17);break;
    case Mark::Close:case Mark::Cross:l(4,4,16,16);l(4,16,16,4);break;
    case Mark::Check:l(2,10,8,16);l(8,16,18,4);break;
    case Mark::Code:l(7,5,2,10);l(2,10,7,15);l(13,5,18,10);l(18,10,13,15);break;
    case Mark::Document:rect(4,1,16,19);l(7,6,13,6);l(7,10,13,10);l(7,14,11,14);break;
    case Mark::Audio:for(float i=0;i<5;i++){float h=7-std::abs(i-2)*2;l(2+4*i,10-h,2+4*i,10+h);}break;
    default:for(int i=0;i<3;i++){float y=4+6.f*i;l(2,y,18,y);dot(i==1?13.f:7.f,y,2.3f);}break;
    }
}
}
