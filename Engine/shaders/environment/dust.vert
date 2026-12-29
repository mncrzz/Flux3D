#version 330 core
uniform mat4 vp,sunVP;
uniform vec3 eye,sunDirection;
uniform sampler2DShadow shadowMap;
uniform float time,height;
out float brightness;

float hash11(float p){
    vec3 n=fract(vec3(p)*vec3(.1231,.1017,.1099));
    n+=dot(n,n.yzx+33.33);
    return fract((n.x+n.y)*n.z);
}

void main(){
    float i=float(gl_VertexID);
    vec3 t=vec3(hash11(i),hash11(i+2886.2),hash11(i+1032.8));
    float size=hash11(i+651.5);
    float phase=time*(.47+size*.22)+21.17*t.x+5.584*t.z;
    // A slow current crosses the room. Dust moves in world space so that
    // nearby motes drift past the lens and disappear behind solid objects.
    vec3 p=vec3(t.x*11.88-6.089,t.y*7.65+.24,t.z*28.97-14.49);
    p.x+=.162*sin(phase)+.083*sin(time*.8+p.z*.29);
    p.y+=.214*cos(phase*.315+p.x*.72)+.078*sin(phase*.862+p.z);
    p.z+=.199*sin(phase*.364+p.y);
    gl_Position=vp*vec4(p,1.);
    float d=distance(p,eye);
    vec3 sc=(sunVP*vec4(p,1.)).xyz*.5+.5;
    float vis=textureLod(shadowMap,sc,0.);
    float forward=max(0.,dot(sunDirection,normalize(p-eye)));
    float fade=smoothstep(.22,.74,d)*(1.-smoothstep(8.,16.,d));
    float defocus=1.-smoothstep(.3,1.18,d);
    gl_PointSize=clamp(height/1080.*(1.33+size*1.67+defocus*3.4),1.,9.);
    brightness=fade*vis*(.014+.238*size*size*size*size)*(.43+1.29*forward*forward)
              *min(1.65,3.8/max(d,.01))*(1.-defocus*.82);
}
