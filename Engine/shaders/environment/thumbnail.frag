#version 330 core
in vec3 P, N, albedoScale;
in vec2 uv;
out vec4 color;
uniform sampler2D albedo;
uniform vec3 eyeDir;
uniform bool textured, mask;
void main() {
    vec4 texel=textured ? texture(albedo,vec2(uv.x,1.-uv.y)):vec4(1.);
    if(mask && texel.a<.36) discard;
    vec3 n=normalize(N)*(gl_FrontFacing?1.:-1.);
    vec3 l=normalize(vec3(-.25,.84,.475));
    vec3 base=texel.rgb*albedoScale;
    float edge=pow(1.-clamp(dot(n,eyeDir),0.,1.),4.);
    vec3 c=base*(.29+1.6*max(dot(l,n),0.)+.19*n.y);
    c+=.07*pow(max(0.,dot(n,normalize(l+eyeDir))),26.);
    c+=vec3(.34,.49,.66)*.12*edge;
    color=vec4(pow(c*2.7/(1.+c*2.7),vec3(.4545)),1.);
}
