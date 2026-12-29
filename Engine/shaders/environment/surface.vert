#version 330 core
layout(location=0) in vec3 position;
layout(location=1) in vec4 normal;
layout(location=2) in vec2 tex;
layout(location=3) in vec4 tint;
layout(location=4) in vec2 chart;
layout(location=5) in vec4 irradiance;
layout(location=6) in vec4 moment;
uniform mat4 vp;
uniform mat4 objectMatrix;
uniform mat3 objectNormal;
uniform vec3 objectTint;
uniform vec2 tiling;
out vec3 P, N, albedoScale, vertexDirection;
out vec3 fxLocalPosition;
out vec2 uv, lightUV;
out vec4 vertexLight;
void main(){
    fxLocalPosition=position;
    P=vec3(objectMatrix*vec4(position,1.));
    gl_Position=vp*vec4(P,1.);
    N=objectNormal*normal.xyz;
    uv=tex*tiling;
    albedoScale=tint.rgb*tint.rgb*4.*objectTint;
    lightUV=chart;
    vertexLight=irradiance;
    vertexDirection=objectNormal*(moment.xyz*2.-1.);
}
