#version 330 core
layout(location=0) in vec3 position;
layout(location=2) in vec2 uv;
uniform mat4 vp;
uniform mat4 objectMatrix;
out vec2 tex;
void main(){
    gl_Position=vp*objectMatrix*vec4(position,1);
    tex=vec2(uv.x,1.-uv.y);
}
