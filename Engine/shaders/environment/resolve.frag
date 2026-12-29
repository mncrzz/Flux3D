#version 330 core
in vec2 TexCoords;
uniform sampler2D rigMotion;
uniform bool movingRig;
out vec4 result;
uniform sampler2D hdr,depthMap,air,history;
uniform mat4 invVP,previousVP;
uniform vec3 eye,sun;
uniform bool accumulate;
uniform float scattering,density;
uniform int diagnostic;
uniform mat4 nowVP;
uniform float ssrAmount;
vec3 screenBounce(vec3 p,vec3 n,vec3 fallback,float rough){
    vec3 incident=normalize(p-eye);
    if(dot(n,incident)>0.)n=-n;
    vec3 dir=reflect(incident,n);
    vec3 origin=p+.032*n;
    float d=.055;
    float prevDz=-1.;
    float last=0.;
    for(int i=0;i<28;i++){
        vec4 clip=nowVP*vec4(origin+dir*d,1.);
        if(clip.w<.04)break;
        vec2 st=clip.xy/clip.w*.5+.5;
        if(any(greaterThan(abs(st-.5),vec2(.499))))break;
        float z=texture(depthMap,st).x*2.-1.;
        float dz=clip.w-1./(invVP*vec4(st*2.-1.,z,1.)).w;
        if(dz>0. && prevDz<=0. && dz<.072+.239*d){
            float a=last,b=d;
            for(int j=0;j<4;j++){
                float t=.5*(a+b);
                vec4 pt=nowVP*vec4(origin+dir*t,1.);
                st=pt.xy/pt.w*.5+.5;
                float depth=texture(depthMap,st).x;
                if(pt.z/pt.w>2.*depth-1.)b=t;else a=t;
            }
            vec2 edge=min(st,1.-st);
            float confidence=smoothstep(.0,.086,min(edge.x,edge.y))*(1.-smoothstep(4.,12.,d));
            confidence*=smoothstep(.09,.32,d)*ssrAmount*rough;
            float fres=.28+.64*pow(1.-clamp(-dot(incident,n),0.,1.),4.);
            return mix(fallback,min(texture(hdr,st).rgb,vec3(3.2)),confidence*fres);
        }
        last=d;prevDz=dz;
        d=d*1.181+.021;
    }
    return fallback;
}

vec3 toYCoCg(vec3 c){
    return vec3(.25*c.r+.5*c.g+.25*c.b,.5*c.r-.5*c.b,-.25*c.r+.5*c.g-.25*c.b);
}
vec3 rgb(vec3 c){
    return vec3(c.x+c.y-c.z,c.x+c.z,c.x-c.y-c.z);
}
// Separable Catmull-Rom reconstruction, combining each central pair with
// hardware linear filtering. Prevents the progressive loss of fine detail.
vec4 historyAt(vec2 uv,vec2 size){
    vec2 p=uv*size;
    vec2 center=floor(p-.5)+.5;
    vec2 t=p-center;
    vec2 w0=t*(-.5+t*(1.-.5*t));
    vec2 w1=1.+t*t*(-2.5+1.5*t);
    vec2 w2=t*(.5+t*(2.-1.5*t));
    vec2 w3=t*t*(-.5+.5*t);
    vec2 w12=w1+w2;
    vec2 middle=(center+w2/w12)/size;
    vec2 left=(center-1.)/size;
    vec2 right=(center+2.)/size;
    vec4 c=texture(history,middle)*w12.x*w12.y;
    c+=texture(history,vec2(left.x,middle.y))*w0.x*w12.y;
    c+=texture(history,vec2(right.x,middle.y))*w3.x*w12.y;
    c+=texture(history,vec2(middle.x,left.y))*w12.x*w0.y;
    c+=texture(history,vec2(middle.x,right.y))*w12.x*w3.y;
    return c/(w12.x+w12.y-w12.x*w12.y);
}
void main() {
    vec2 uv=TexCoords;
    float z=texture(depthMap,uv).r;
    vec4 h=invVP*vec4(uv*2.-1.,z*2.-1.,1.);
    vec3 p=h.xyz/h.w;
    float depth=length(p-eye);
    vec2 halfDim=vec2(textureSize(air,0));
    vec2 px=uv*halfDim-.5, f=fract(px);
    vec2 light=vec2(0);
    float weight=0.;
    for(int y=0;y<2;++y) for(int x=0;x<2;++x){
        vec2 st=(floor(px)+vec2(x,y)+.5)/halfDim;
        vec3 a=texture(air,st).rgb;
        vec2 blend=mix(1.-f,f,vec2(x,y));
        float w=blend.x*blend.y/(1.+8.*abs(depth-a.z)/max(.15,depth));
        light+=a.xy*w;
        weight+=w;
    }
    light/=max(weight,.00001);
    float fade=1.-exp(-density*min(depth,51.));
    vec3 fog=vec3(.103,.13,.166)*fade;
    fog+=sun*(scattering*density)*light.x;
    float diffuse=(1.-fade)*(1.-light.y);
    vec4 raw=texture(hdr,uv);
    vec3 dx=dFdx(p),dy=dFdy(p);
    if(ssrAmount>0. && diagnostic==0 && raw.a>.43 && raw.a<.997 && depth<28.)
        raw.rgb=screenBounce(p,normalize(cross(dx,dy)),raw.rgb,smoothstep(0.,.55,1.-raw.a));
    vec3 current=raw.rgb*diffuse+fog;
    if(diagnostic!=0){
        result=vec4(diagnostic==5?raw.rgb*(1.-light.y):raw.rgb,1./h.w);
        return;
    }
    vec4 last=previousVP*vec4(p,1.);
    vec2 prev=last.xy/last.w*.5+.5;
    float viewZ=1./h.w;
    if(movingRig){
        vec4 mv=texture(rigMotion,uv);
        if(mv.a>0. && abs(mv.a-viewZ)<max(.004,.016*viewZ)){
            prev=uv+mv.xy;
            last.w=mv.z;
        }
    }
    if(accumulate && last.w>0. && all(greaterThan(prev,vec2(0))) && all(lessThan(prev,vec2(1)))){
        vec4 old=historyAt(prev,vec2(textureSize(history,0)));
        vec2 pixel=1./vec2(textureSize(hdr,0));
        vec3 lo=vec3(999.),hi=vec3(-999.),sum=vec3(0),sq=vec3(0);
        for(int i=-1;i<=1;i++) for(int j=-1;j<=1;j++){
            vec3 c=toYCoCg(texture(hdr,uv+vec2(i,j)*pixel).rgb*diffuse+fog);
            lo=min(lo,c);hi=max(hi,c);
            sum+=c;sq+=c*c;
        }
        vec3 avg=sum/9.;
        vec3 sigma=sqrt(abs(sq/9.-avg*avg));
        vec3 allowance=vec3(.0015)+abs(avg)*.048+fog*.37;
        lo=max(lo,avg-1.42*sigma)-allowance;
        hi=min(hi,avg+1.42*sigma)+allowance;
        vec3 clipped=max(vec3(0),rgb(clamp(toYCoCg(old.rgb),lo,hi)));
        float disagreement=abs(old.a-last.w)/max(.1,last.w);
        float speed=length((prev-uv)/pixel);
        float blend=mix(.879,.631,smoothstep(.86,15.,speed));
        blend*=1.-smoothstep(.012,.17,disagreement)*smoothstep(.82,3.,speed);
        current=mix(current,clipped,blend);
    }
    result=vec4(max(current,vec3(0)),viewZ);
}
