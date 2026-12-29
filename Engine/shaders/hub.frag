#version 330 core
in vec3 normal;
in vec3 worldPos;
in float seam;
out vec4 color;
float band(float x,float w){return exp(-x*x/(w*w));}
void main(){
    vec3 N=normalize(normal);
    vec3 V=normalize(vec3(-worldPos.xy,12.));
    vec3 R=reflect(-V,N);
    float fres=pow(1.-clamp(dot(N,V),0.,1.),3.);
    vec3 metal=vec3(.014,.028,.075)+vec3(.05,.16,.41)*max(.0,N.y-.35*N.x);
    metal+=vec3(.11,.38,1.15)*band(R.x+.68,.21);
    metal+=vec3(.30,.64,1.1)*band(R.y-.63,.18);
    metal+=vec3(.88,.96,1.)*band(R.y-.68,.055);
    metal+=vec3(.84,.94,1.)*band(R.x-.77,.081)*smoothstep(-.4,.28,R.y);
    metal+=vec3(.065,.19,.52)*band(R.y+.58,.14);
    metal+=vec3(.22,.51,.91)*fres;
    metal*=mix(.19,1.,seam)*smoothstep(-2.6,.68,worldPos.z);
    metal*=1.-smoothstep(2.15,3.64,abs(worldPos.y));
    color=vec4(vec3(.036,.054,.084)+.97*(1.-exp(-metal*1.38)),1.);
}
