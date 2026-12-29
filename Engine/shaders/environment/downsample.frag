#version 330 core
in vec2 TexCoords;
out vec4 result;
uniform sampler2D inputMap;
uniform bool firstLevel;
void main(){
    vec2 px=1./vec2(textureSize(inputMap,0));
    vec3 weighted=vec3(0);
    float total=0.;
    for(int i=-1;i<=1;i++) for(int j=-1;j<=1;j++){
        vec3 tap=texture(inputMap,TexCoords+vec2(i,j)*px*1.21).rgb;
        float w=(i==0?2.:1.)*(j==0?2.:1.);
        if(firstLevel) w/=1.+.077*max(tap.r,max(tap.b,tap.g));
        weighted+=tap*w;
        total+=w;
    }
    result=vec4(weighted/total,1);
}
