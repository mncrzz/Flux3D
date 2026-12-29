#version 330 core
in float brightness;
out vec4 color;
void main(){
    vec2 p=gl_PointCoord*2.-1.;
    float profile=max(0.,1.-dot(p,p));
    color=vec4(vec3(1.,.876,.686)*brightness*profile*profile,0.);
}
