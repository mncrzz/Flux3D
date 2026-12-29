#version 330 core
layout(location=0) in vec3 position;
uniform mat4 projection,view,model;
void main(){
    vec3 world=vec3(model*vec4(position,1.));
    gl_Position=projection*view*vec4(world,1.);
}
