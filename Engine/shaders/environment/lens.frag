#version 330 core
in vec2 TexCoords;
uniform sampler2D rigMotion;
uniform bool movingRig;
out vec4 color;
uniform sampler2D imageMap,meter,level0,level1,level2,level3,level4;
uniform float ev,grain,ca,barrel,vignette,time;
uniform sampler2D depthMap;
uniform mat4 previousFromCurrent;
uniform float shutter;
uniform bool autoExposure;
#include "camera.glsl"
float cameraZ(vec2 uv){return texture(imageMap,uv).a;}

float rand(vec2 v) {
    vec3 a=fract(vec3(v.xyx)*vec3(.1031,.1030,.0973));
    a+=dot(a,a.yzx+33.33+fract(time*.746)*8.);
    return fract((a.x+a.y)*a.z);
}
vec3 film(vec3 x){
    // Soft shoulder in a wider gamut, followed by the display transfer.
    mat3 inputSim=mat3(.79,.055,.034,.168,.886,.139,.042,.059,.827);
    mat3 outputSim=mat3(1.285,-.077,-.04,-.233,1.151,-.189,-.052,-.074,1.229);
    x=max(vec3(0),inputSim*x);
    vec3 numerator=x*(x+.068)-.000028;
    vec3 denom=x*(.983729*x+.432951)+.238081;
    vec3 c=max(vec3(0),outputSim*(numerator/denom));
    return mix(12.92*c,1.055*pow(c,vec3(1./2.4))-.055,step(.0031308,c));
}

void main(){
    vec2 p=TexCoords*2.-1.;
    vec2 size=vec2(textureSize(imageMap,0));
    float aspect=size.x/size.y;
    float r2=dot(p*p,vec2(aspect*aspect,1.))/(1.+aspect*aspect);
    // Inverse mapping stays inside the overscan buffer. No black corners.
    float distortion=(1.+barrel*(r2*.87+r2*r2*.13))/(1.+barrel);
    vec2 q=.5+.5*p*distortion;
    if(diagnostic>0){
        vec4 raw=texture(imageMap,q);
        color=vec4(debugSurface(raw.rgb,raw.a,raw.r),1.);
        return;
    }
    vec2 fringe=p*ca*r2/size;
    vec3 c=texture(imageMap,q).rgb;
    c.r=texture(imageMap,q+fringe).r;
    c.b=texture(imageMap,q-fringe).b;
    vec2 px=1./size;
    vec3 small=(texture(imageMap,q+px*vec2(1,0)).rgb+texture(imageMap,q-px*vec2(1,0)).rgb+
                texture(imageMap,q+px*vec2(0,1)).rgb+texture(imageMap,q-px*vec2(0,1)).rgb)*.25;
    c+=clamp(c-small,-c*.39,c*.39)*mix(.87,-.15,smoothstep(.464,.998,r2));
    // Bound the integration interval to a physical shutter time. The alpha
    // of the TAA buffer holds linear depth, protecting nearby silhouettes.
    if(shutter>0.) {
        float z=texture(depthMap,q).r;
        vec4 old=previousFromCurrent*vec4(q*2.-1.,z*2.-1.,1.);
        vec2 shift=(old.xy/max(old.w,.0001)*.5+.5-q)*size*shutter;
        float center=texture(imageMap,q).a;
        if(movingRig){
            vec4 mv=texture(rigMotion,q);
            bool joint=mv.w>0. && abs(mv.w-center)<max(.012,.065*center) && mv.z>0.;
            if(joint) shift=mv.xy*size*shutter;
        }
        float speed=length(shift);
        if(speed>.66 && old.w>0.) {
            vec2 path=shift*px*min(1.,.008*size.y/speed);
            vec3 sum=c;
            float total=1.;
            for(int j=-3;j<=3;++j) {
                if(j==0) continue;
                vec4 neighbor=texture(imageMap,q+path*(float(j)/7.));
                float w=1.-smoothstep(.032,.19,abs(neighbor.a-center)/max(.2,center));
                sum+=neighbor.rgb*w;
                total+=w;
            }
            c=mix(c,sum/total,.88*smoothstep(.66,2.1,speed));
        }
    }
    vec3 scatter=.11*texture(level0,q).rgb+.194*texture(level1,q).rgb
                +.278*texture(level2,q).rgb+.252*texture(level3,q).rgb+.166*texture(level4,q).rgb;
    c=focusBlur(imageMap,q,c,cameraZ(q));
    c=mix(c,scatter,.041*(referenceView()?1.:grade.z));
    c*=(referenceView()?1.:ev)*(autoExposure?exp2(texture(meter,vec2(.5)).x):1.);
    c*=max(.11,1.-vignette*(.6*r2+.72*r2*r2));
    c=film(c*vec3(1.0,1.022,1.04));
    float y=dot(c,vec3(.2126,.7152,.0722));
    c=mix(vec3(y),c,.852);
    c=(c-.43)*1.055+.427;
    c+=vec3(.019,.026,.034)*pow(1.-clamp(y,0.,1.),2.);
    c=finishGrade(c);
    float grit=rand(gl_FragCoord.xy)+rand(gl_FragCoord.yx+73.)-1.;
    c+=grit*grain*(1.15-.78*y);
    color=vec4(clamp(c,0.,1.),1.);
}
