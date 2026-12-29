#version 330 core
in vec2 TexCoords;
out vec4 color;
uniform mat4 invVP;
uniform vec3 camera;
uniform float azimuth;
uniform sampler2D sky;
void main(){
    vec4 farPoint=invVP*vec4(TexCoords*2.-1.,1,1);
    vec3 d=normalize(farPoint.xyz/farPoint.w-camera);
    vec2 uv=vec2(atan(d.z,d.x)*.15915494+azimuth,acos(clamp(d.y,-1.,1.))*.31830989);
    color=vec4(textureLod(sky,uv,0.).rgb,1);
}
