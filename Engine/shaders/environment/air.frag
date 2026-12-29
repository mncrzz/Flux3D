#version 330 core
in vec2 TexCoords;
out vec4 result;
uniform sampler2D depthMap;
uniform sampler2DShadow sunMap;
uniform mat4 invVP,sunVP;
uniform vec3 eye,sunDir;
uniform int sampleCount;
uniform float phase,radius,occlusion;

vec3 position(vec2 uv) {
    ivec2 dim=textureSize(depthMap,0);
    ivec2 address=clamp(ivec2(uv*vec2(dim)),ivec2(0),dim-1);
    vec2 sampleUV=(vec2(address)+.5)/vec2(dim);
    vec4 h=invVP*vec4(sampleUV*2.-1.,texelFetch(depthMap,address,0).r*2.-1.,1.);
    return h.xyz/h.w;
}
float visibility(vec3 p) {
    if(min(p.x,p.y)<.001 || max(p.x,p.y)>.999) return 1.;
    return texture(sunMap,p);
}
vec3 nearer(vec3 a,vec3 b){return dot(a,a)<dot(b,b)?a:b;}
void main(){
    vec2 px=1./vec2(textureSize(depthMap,0));
    // At half resolution TexCoords falls exactly on the boundary of four
    // full-resolution depth texels. Centre all normal samples on one texel.
    vec2 uv=(floor(TexCoords/px+.5)+.5)*px;
    vec3 surface=position(uv);
    vec3 diff=surface-eye;
    float depth=max(.001,length(diff));
    vec3 view=diff/depth;
    float seed=fract(52.982*.999*fract(dot(gl_FragCoord.xy,vec2(.06711056,.00583715)))+.61803399*phase);
    float obscured=0.;
    if(occlusion>0. && depth<30.) {
        vec3 dx=nearer(position(uv+vec2(px.x,0))-surface,surface-position(uv-vec2(px.x,0)));
        vec3 dy=nearer(position(uv+vec2(0,px.y))-surface,surface-position(uv-vec2(0,px.y)));
        vec3 rawNormal=cross(dx,dy);
        vec3 n=rawNormal*inversesqrt(max(dot(rawNormal,rawNormal),1.e-22));
        float angle=seed*6.2831853;
        vec2 radial=vec2(cos(angle),sin(angle));
        vec2 extent=px*clamp(radius/max(.00001,length(dy)),4.,100.);
        for(int i=0;i<14;i++){
            float r=(float(i)+.7)/14.;
            vec3 delta=position(uv+radial*(.04+r*r*.96)*extent)-surface;
            float d=max(.001,length(delta));
            obscured+=max(0.,dot(n,delta)/d-.115)*(1.-smoothstep(.0,radius,d));
            radial=mat2(-.73737,.67549,-.67549,-.73737)*radial;
        }
        obscured=clamp(obscured/14.*occlusion*2.7,0.,.77);
    }
    float rayLength=min(depth,41.);
    float lit=0.;
    if(sampleCount>0){
        vec3 origin=(sunVP*vec4(eye,1.)).xyz*.5+.5;
        vec3 stepVec=(sunVP*vec4(view,0.)).xyz*.5*(rayLength/float(sampleCount));
        vec3 p=origin+stepVec*seed;
        for(int i=0;i<sampleCount;++i) {
            lit+=visibility(p);
            p+=stepVec;
        }
        float forward=max(0.,dot(sunDir,view));
        lit*=rayLength/float(sampleCount)*(.36+.77*forward*forward+3.*pow(forward,12.));
    }
    result=vec4(lit,obscured,depth,1.);
}
