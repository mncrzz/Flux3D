#version 330 core
in vec2 tex;
uniform bool cutout;
uniform sampler2D albedo;
void main(){
    if(cutout && texture(albedo,tex).a<.45) discard;
}
