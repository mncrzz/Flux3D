#include "renderer/HandRig.h"
#include <glm/gtc/matrix_transform.hpp>
#include <glm/gtc/constants.hpp>
#include <algorithm>
#include <cmath>

namespace Flux {
using namespace glm;
namespace {
const vec3 X(1,0,0),Y(0,1,0),Z(0,0,1);
mat4 move(vec3 p) {return translate(mat4(1),p);}
mat4 rot(vec3 axis,float deg) {return rotate(mat4(1),radians(deg),axis);}
mat4 around(vec3 p,mat4 turn) {return move(p)*turn*move(-p);}
mat4 place(vec3 pt,vec3 euler=vec3(0)) {
    return move(pt*.001f)*rot(Y,euler.y)*rot(Z,euler.z)*rot(X,euler.x);
}
vec3 locate(const mat4& a,vec3 p) {return vec3(a*vec4(p,1));}
float ramp(float a,float b,float x) {return smoothstep(a,b,x);}
float on(float t,float a,float b,float c,float d) {return ramp(a,b,t)*(1-ramp(c,d,t));}
mat4 blend(const mat4& a,const mat4& b,float k) {
    return move(mix(vec3(a[3]),vec3(b[3]),k))*mat4_cast(slerp(quat_cast(a),quat_cast(b),k));
}
using Finger=std::array<vec3,4>;
using Digits=std::array<Finger,5>;
const Digits rightBind{{
    {{{-10,22,-18},{-27,40,-37},{-30,56,-66},{-29,59,-91}}},
    {{{0,31,-87},{0,34,-120},{0,37,-143},{0,39,-164}}},
    {{{1,10,-91},{1,10,-129},{1,11,-155},{1,12,-176}}},
    {{{0,-11,-86},{0,-13,-121},{0,-15,-144},{0,-17,-164}}},
    {{{-3,-30,-76},{-3,-34,-104},{-3,-37,-121},{-3,-40,-139}}}
}};
struct Hand {
    mat4 wrist;
    Digits bind=rightBind,local;
    Hand(bool left,vec3 p,vec3 r):wrist(place(p,r)) {
        if(left)for(auto& path:bind) for(auto& q:path) q.x*=-1;
        local=bind;
    }
    void aim(int finger,vec3 joint,vec3 bend,vec3 tip,float amount=1) {
        const mat4 inv=inverse(wrist);
        int i=0;
        for(auto p:{joint,bend,tip}) {
            ++i;
            auto& dst=local[finger][i];
            dst=mix(dst,locate(inv,p*.001f)*1000.f,amount);
        }
    }
    void mixTo(const Hand& next,float t) {
        if(t<=0)return;
        wrist=blend(wrist,next.wrist,t);
        for(int i=0;i<5;++i)for(int j=1;j<=3;++j) {
            local[i][j]=mix(local[i][j],next.local[i][j],t);
        }
    }
    void emit(const mat4& space,mat4* out) const {
        out[0]=space*wrist;
        for(int i=0;i<5;++i) {
            const auto& a=bind[i];
            const auto& b=local[i];
            vec3 start=a[0];
            for(int j=0;j<3;++j) {
                vec3 axis=a[j+1]-a[j],target=b[j+1]-start;
                float l=length(axis),d=length(target);
                vec3 dir=d>.05f?target/d:axis/l;
                float scale=clamp(d/l,.76f,1.19f);
                // Align each segment without Euler flips at a curled tip.
                // Limit changing length during a blend and preserve volume.
                mat3 stretch(1);
                stretch+=outerProduct(axis/l,axis/l)*(scale-1);
                mat4 linear=mat4_cast(quat(axis/l,dir))*mat4(stretch);
                out[i*3+j+1]=out[0]*move(start*.001f)*linear*move(-a[j]*.001f);
                start+=dir*l*scale;
            }
        }
    }
};

Hand pistolHand(float engaged,float squeeze,float release) {
    Hand h(false,{11,-71,96},{2.f,-12.1f,1.1f});
    h.aim(0,{-16,-36,56},{-25,-29,26},{-23,-26,3});
    h.aim(0,{-17,-44,55},{-23,-43,27},{-19,-41,5},release);
    h.aim(1,{26,-21,-17},{22,-18,-42},{20,-18,-63});
    h.aim(1,{27,-33,-19},{9,-34,-31+squeeze*4},{-7,-34,-27+squeeze*4},engaged);
    h.aim(2,{1,-57,-16},{-20,-57,-10},{-23,-58,9});
    h.aim(3,{2,-77,-10},{-18,-77,-6},{-24,-78,13});
    h.aim(4,{4,-96,-1},{-13,-96,-1},{-22,-97,13});
    return h;
}

Hand support(int gun,float pump) {
    if(gun==0) {
        Hand h(true,{-43,-74,68},{.7f,-3.3f,-3.f});
        h.aim(0,{-40,-42,15},{-32,-29,-17},{-25,-22,-43});
        h.aim(1,{-14,-53,-34},{8,-55,-35},{24,-57,-24});
        h.aim(2,{-9,-71,-30},{13,-73,-27},{25,-74,-14});
        h.aim(3,{-11,-89,-23},{8,-90,-20},{20,-91,-9});
        h.aim(4,{-15,-105,-12},{2,-106,-12},{17,-105,-3});
        return h;
    }
    if(gun==1) {
        Hand h(true,{-31,-67,-146},{4,-3.8f,1.1f});
        h.aim(0,{-32,-32,-190},{-28,-18,-219},{-27,-9,-243});
        h.aim(1,{-4,-39,-250},{15,-40,-242},{23,-41,-225});
        h.aim(2,{0,-57,-246},{21,-59,-232},{24,-60,-211});
        h.aim(3,{-2,-76,-241},{17,-77,-231},{21,-78,-212});
        h.aim(4,{-5,-94,-237},{12,-95,-232},{19,-94,-217});
        return h;
    }
    // Cradle the two horizontal fore-ends from underneath. Their stock
    // heights, thumb clearances and grip diameters differ.
    bool pumpGun=gun==3;
    float z=pumpGun?-307.f:-264.f;
    float y=pumpGun?14.f:0.f;
    Hand h(true,{-81,-42+y,z+34},{-49,-18,69});
    h.aim(0,{-49,-13+y,z+1},{-31,3+y,z-20},{-29,3+y,z-46});
    for(int k=0;k<4;k++) {
        float depth=z-28+20.f*k;
        float wy= -62+y;
        float w=pumpGun?35.f:28.f;
        h.aim(k+1,{w-12,wy,depth},{w,wy+18,depth+1},{w,wy+36,depth+1});
    }
    if(pumpGun) h.wrist=move(Z*.089f*pump)*h.wrist;
    return h;
}


Hand released(float curl) {
    Hand h(true,{-119,-152,98},{-16,13,-21});
    h.aim(0,{-91,-99,71},{-83,-86,43},{-82,-82,20});
    for(int k=0;k<4;k++) {
        float y=-123.f-k*17;
        h.aim(k+1,{-105+k*3.f,y,-5+k*4.f},{-90+k*3.f,y,-21+k*5.f},{-72+k*2.f,y,-23+k*6.f},curl);
    }
    return h;
}
Hand clipHold(bool rifle) {
    Hand h(true,rifle?vec3(-36,-169,2):vec3(-31,-176,111),rifle?vec3(3,-4,-1):vec3(15,-3,-5));
    if(rifle){
        h.aim(0,{-33,-120,-37},{-26,-105,-68},{-22,-102,-93});
        for(int k=0;k<4;++k) {
            float y=-131-k*16.f;
            h.aim(k+1,{-23,y,-125},{-3,y,-143},{17,y,-137});
        }
    } else {
        h.aim(0,{-26,-133,69},{-22,-117,42},{-21,-108,19});
        for(int k=0;k<4;k++) {
            float y=-129-k*15.f;
            h.aim(k+1,{-6,y,3+k*4.f},{12,y,9+k*4.f},{20,y,25+k*4.f});
        }
    }
    return h;
}
Hand slideHold(float distance) {
    Hand h(true,{-34,-27,80},{5,2,-16});
    h.aim(0,{-21,-1,42},{-22,3,14},{-21,4,-10});
    for(int k=0;k<4;k++){
        float z=-26+18.f*k;
        h.aim(k+1,{-7,21,z},{14,19,z},{22,1,z});
    }
    h.wrist=move(Z*distance)*h.wrist;
    return h;
}
Hand shellHold() {
    Hand h(true,{-31,-119,12},{10,-4,-7});
    h.aim(0,{-24,-86,-18},{-19,-68,-45},{-6,-71,-66});
    for(int k=0;k<4;k++){
        float y=-82-15.f*k;
        h.aim(k+1,{-7,y,-103},{10,y,-91},{18,y,-76});
    }
    return h;
}
mat4 axes(vec3 d,vec3 up=Y) {
    vec3 z=normalize(d),x=cross(up,z);
    if(dot(x,x)<.001f)x=cross(X,z);
    x=normalize(x);
    return mat4(vec4(x,0),vec4(cross(z,x),0),vec4(z,0),vec4(0,0,0,1));
}
} // namespace

void HandRig::solve(const Input& f,std::array<mat4,9>& joints) {
    float t=f.reload;
    const bool pistol=f.weapon==0,shotgun=f.weapon==3;
    float release=on(t,.024f,.156f,.218f,.322f);
    float relax=on(t,.039f,.218f,1.203f,1.47f);
    Hand right=pistolHand(f.engaged,f.trigger,release);
    Hand left=support(f.weapon,f.pump);
    mat4 mag(1);
    drop=false;
    if(t<0) dropIndex=-1;
    if(t>=0 && !shotgun) {
        // Right thumb actuates the release. The ejected magazine retains
        // its world-space momentum and no longer inherits the gun's roll.
        if(t>=.168f && t<.821f) {
            if(dropIndex!=f.weapon) {
                dropIndex=f.weapon;
                droppedOrigin=vec3(f.gun[3]);
                droppedOrientation=quat_cast(f.gun);
                droppedSpeed=mat3(f.gun)*vec3(-.074f,-1.34f,pistol?.393f:-.176f);
            }
            float a=t-.168f;
            vec3 c=pistol?vec3(0,-.076f,.023f):vec3(0,-.095f,-.089f);
            falling=move(droppedOrigin+droppedSpeed*a-Y*4.9f*a*a)*mat4_cast(droppedOrientation)*
                    around(c,rot(X,122.f*a*a)*rot(Z,-331.f*a*a));
            drop=true;
        }
        // The new magazine comes up from the vest. A long approach gives
        // way to a short straight travel along the insert axis and a tap.
        float bring=ramp(.547f,.889f,t),seat=ramp(.861f,1.031f,t);
        vec3 enter=pistol?vec3(0,-119,36):vec3(0,-143,-20);
        vec3 pickup=pistol?vec3(-109,-336,149):vec3(-153,-378,113);
        vec3 loose=mix(pickup,enter,bring);
        loose.x-=27*std::sin(bring*pi<float>());
        vec3 wobble=vec3(-8,-18,27)*(1-bring);
        mag=place(loose*(1-seat),wobble);
        Hand transit=released(.806f),hold=clipHold(!pistol);
        float leave=ramp(.012f,.211f,t),pick=ramp(.204f,.535f,t);
        float letGo=ramp(1.038f,1.183f,t);
        hold.wrist=mag*hold.wrist;
        left.mixTo(transit,leave);
        left.mixTo(hold,pick);
        left.mixTo(transit,letGo);
        float comeBack=ramp(1.161f,1.534f,t);
        if(f.wasDry && pistol) {
            float rack=on(t,1.053f,1.225f,1.326f,1.544f);
            left.mixTo(slideHold(f.shutter),rack);
        }
        left.mixTo(support(f.weapon,0),comeBack);
        float arc=std::sin(comeBack*pi<float>());
        left.wrist=move(vec3(-.028f,.033f,-.022f)*arc)*left.wrist;
    } else if(t>=0) {
        float insert=ramp(.044f,.225f,f.feed);
        vec3 p=mix(vec3(-68,-214,123),vec3(-1,43,9),insert);
        mag=place(p,vec3(11,-12,28)*(1-insert));
        auto hold=shellHold();
        hold.wrist=mag*hold.wrist;
        float take=on(t,0,.297f,1.17f,1.586f);
        auto away=released(.74f);
        away.wrist=place({-101,-325,116},{-10,-12,-29});
        hold.mixTo(away,ramp(.244f,.491f,f.feed));
        left.mixTo(hold,take);
        left.wrist=move(vec3(-.061f,-.042f,.013f)*std::sin(take*pi<float>()))*left.wrist;
    }
    // Inspection rotates on the right wrist and relaxes the supporting
    // fingers. Re-establish contact before the firearm returns to ready.
    float inspect=on(f.inspect,.13f,.61f,1.791f,2.382f);
    if(inspect>0 && pistol) {
        Hand relaxed=released(.82f);
        relaxed.wrist=place({-54,-163,88},{11,-17,-49});
        left.mixTo(relaxed,inspect);
        left.wrist=move(vec3(-.058f,-.021f,0)*std::sin(inspect*pi<float>()))*left.wrist;
    }
    joints[3]=f.gun*mag;
    right.emit(f.gun,&bones[0]);
    left.emit(f.gun,&bones[16]);
    for(int k=0;k<2;k++){
        float s=k?-1.f:1.f;
        vec3 wrist=vec3(bones[k*16][3]);
        vec3 rest={s*(k?.719f:.63f),-.441f,1};
        vec3 shoulder=locate(f.camera,{s*.215f,-.079f,.115f});
        vec3 delta=wrist-shoulder;
        float d=std::max(length(delta),.08f);
        vec3 axis=delta/d;
        vec3 plane=mat3(f.camera)*vec3(s*(.55f+relax*.21f),-1.f,-.082f);
        plane-=axis*dot(axis,plane);
        float elbowX=clamp((d*d+.329f*.329f-.282f*.282f)/(2*d),.075f,.328f);
        float elbowY=std::sqrt(std::max(.0042f,.329f*.329f-elbowX*elbowX));
        vec3 elbow=shoulder+axis*elbowX+normalize(plane)*elbowY;
        vec3 pole=locate(f.camera,{s*(k?.239f:.274f),-.321f,-.014f});
        vec3 end=mix(pole,elbow,.37f+.13f*f.raise);
        vec3 forearm=normalize(end-wrist);
        vec3 dorsal=mat3(f.camera)*normalize(vec3(-s*.32f,1,.21f));
        vec3 socket=mat3(bones[16*k])*Y;
        const mat4 basis=axes(forearm,mix(dorsal,socket,.268f));
        joints[k+4]=move(wrist)*basis*inverse(axes(rest));
        joints[k+6]=move(wrist)*basis*rot(Z,s*(5.f+f.drift))*inverse(axes(rest));
    }
}
} // namespace Flux
