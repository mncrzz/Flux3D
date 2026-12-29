#version 330 core
layout(location=0) in vec3 position;
layout(location=1) in vec3 normal;
layout(location=2) in vec2 tex;
layout(location=3) in vec4 data;
uniform mat4 vp,model,lastVP,stableVP,lastModel;
// UBO keeps the current and previous poses available together on GL 3.3.
// 0..8 = parts + cuffs, 9..40 = articulated hands.
layout(std140) uniform PoseBlock {
    mat4 current[41];
    mat4 previous[41];
};
uniform bool discardedMagazine;
uniform int part,gun;
uniform bool looseRound;
out vec3 P,N,Q,L;
out vec2 uv,detail;
out vec4 prevClip,nowClip;
flat out int surface;
void main(){
    mat4 m=model,old=lastModel;
    int bone=int(data.y+.5);
    vec3 local=position;
    int a=-1,b=-1;
    float t=1.;
    if(part==0 && bone>=10) {
        b=9+clamp(bone-10,0,31);
        int digit=(b-9)%16;
        a=digit<=1 || (digit-1)%3==0 ? b-digit : b-1;
        t=data.z;
    }else if(part<=1 || (part>=7 && part<=9)) {
        a=b=clamp(bone,0,8);
        if(part==0 && (bone==6||bone==7)){
            vec3 axis=normalize(vec3(bone==6?.63:-.719,-.441,1.));
            a=bone-2;
            t=smoothstep(-.012,.077,dot(position,axis));
        }
    }
    if(a>=0 && !discardedMagazine){
        m=current[a]*(1.-t)+current[b]*t;
        old=previous[a]*(1.-t)+previous[b]*t;
    }
    P=(m*vec4(local,1)).xyz;
    prevClip=lastVP*old*vec4(local,1);
    nowClip=stableVP*vec4(P,1);
    N=normalize(transpose(inverse(mat3(m)))*normal);
    Q=local*1000.;
    L=normal;
    uv=tex;
    surface=clamp(int(data.x+.5),0,31);
    detail=data.zw;
    if(surface==12 || (part==0 && bone>=10)) detail.x=0.;
    gl_Position=vp*vec4(P,1);
    if((discardedMagazine && (bone!=3 || surface==7 || surface==8)) ||
       (part==0 && gun>0 && bone<=3) || (part==9 && bone==3 && !looseRound))
        gl_Position=vec4(0,0,-2,1);
}
