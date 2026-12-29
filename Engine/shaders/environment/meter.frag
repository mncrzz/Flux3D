#version 330 core
out vec4 result;
uniform sampler2D averageMap,previous;
uniform float dt;
uniform bool reset;
void main(){
    float sum=0., total=0.;
    for(int y=0;y<9;y++) for(int x=0;x<16;x++){
        vec2 uv=(vec2(x,y)+.5)/vec2(16,9);
        float l=dot(texture(averageMap,uv).rgb,vec3(.2126,.7152,.0722));
        float weight=1.-smoothstep(.13,.74,length(uv-vec2(.5,.46)))*.83;
        sum+=log2(clamp(l,.006,1.3))*weight;
        total+=weight;
    }
    float key=clamp(log2(.159)-sum/total,-1.34,3.8);
    float prev=texture(previous,vec2(.5)).x;
    float filtered=reset ? key : mix(prev,key,1.-exp(-dt*(prev<key?1.95:4.71)));
    result=vec4(filtered,0,0,1);
}
