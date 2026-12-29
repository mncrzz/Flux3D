#version 330 core
out vec4 FragColor;
in vec2 TexCoords;
uniform sampler2D cameraDepth;
uniform sampler2D selected;
uniform bool gridEnabled,outline,wideLens;
uniform float distortion;
uniform mat4 invViewProjection;
uniform vec3 cameraPos;
vec3 world(vec2 uv,float z){
    vec4 p=invViewProjection*vec4(uv*2.-1.,z,1.);
    return p.xyz/p.w;
}
float lineGrid(vec2 p,float width){
    vec2 d=max(fwidth(p),vec2(.0001));
    vec2 cells=abs(fract(p+.5)-.5)/d;
    vec2 marks=(1.-smoothstep(vec2(0),vec2(width),cells))*(1.-smoothstep(.21,.56,d));
    return max(marks.x,marks.y);
}
void main(){
    vec2 uv=TexCoords;
    if(abs(distortion)>.0001){
        vec2 p=uv*2.-1.;
        if(wideLens){
            vec2 size=vec2(textureSize(cameraDepth,0));
            float r2=dot(p*size,p*size)/dot(size,size);
            p*=(1.+distortion*r2*(.87+.13*r2))/(1.+distortion);
        }else p*=1.+distortion*dot(p,p);
        uv=.5+.5*p;
    }
    vec4 paint=vec4(0);
    if(gridEnabled){
        vec3 start=world(uv,-1.);
        vec3 ray=world(uv,1.)-start;
        float t=-start.y/(abs(ray.y)>.00001?ray.y:.00001);
        vec3 p=start+ray*t;
        float distanceToGrid=length(p-cameraPos);
        vec3 surface=world(uv,texture(cameraDepth,uv).r*2.-1.);
        float d=distanceToGrid;
        float fade=(1.-smoothstep(20.,88.,d))*smoothstep(.014,.19,abs(normalize(ray).y));
        vec2 cell=p.xz;
        float minor=lineGrid(cell,.97);
        float major=lineGrid(cell*.2,1.16);
        vec2 axis=1.-smoothstep(.22,1.24,abs(cell)/max(fwidth(cell),vec2(.0001)));
        vec3 ink=vec3(.39,.428,.475);
        ink=mix(ink,vec3(.34,.55,.79),axis.x);
        ink=mix(ink,vec3(.88,.365,.324),axis.y);
        float coverage=max(max(.28*minor,.52*major),.81*max(axis.x,axis.y));
        // Coplanar meshes take precedence. No raster grid writes to the
        // geometry depth buffer, so it cannot produce AO, shadows or z-fighting.
        float bias=.00022+d*d*.000002;
        if(t>0. && t<1. && length(surface-cameraPos)>d+bias)
            paint=vec4(ink,fade*coverage);
    }
    if(outline){
        vec2 px=1./vec2(textureSize(selected,0));
        float a=texture(selected,uv).r;
        float edge=0.,shadow=0.;
        for(int i=0;i<8;i++){
            float angle=float(i)*.78539816;
            vec2 dir=vec2(cos(angle),sin(angle))*px;
            edge=max(edge,texture(selected,uv+dir*1.8).r);
            shadow=max(shadow,texture(selected,uv+dir*2.9).r);
        }
        edge=clamp(edge-a,0.,1.);
        vec3 accent=vec3(.31,.77,1.);
        if(a>.001)paint=vec4(accent,a*.105);
        if(shadow>a+.001)paint=vec4(mix(vec3(.015,.05,.083),accent,edge),
                                   max((shadow-a)*.69,edge*.995));
    }
    FragColor=paint;
}
