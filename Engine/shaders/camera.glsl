// Camera controls in both compositors. Input is scene-referred linear RGB.
// field.x holds a positive depth in metres. f/stop is approximated by a
// circle of confusion radius measured in pixels at 1080p.
uniform vec4 grade;
uniform vec3 balance;
uniform vec2 focusLens;
uniform bool compareGrade;
uniform int diagnostic;
bool referenceView(){return compareGrade && TexCoords.x<grade.w;}
vec3 finishGrade(vec3 c){
    if(referenceView())return c;
    c*=balance;
    c=(c-.432)*grade.x+.432;
    return mix(vec3(dot(c,vec3(.2126,.7152,.0722))),c,grade.y);
}
float cameraZ(vec2 uv);
vec3 focusBlur(sampler2D source,vec2 uv,vec3 c,float d){
    if(focusLens.y<.01 || referenceView())return c;
    vec2 size=vec2(textureSize(source,0));
    float factor=clamp(1.-focusLens.x/max(d,.035),-1.,1.);
    float radius=abs(factor)*focusLens.y*size.y/1080.;
    if(radius<.48)return c;
    vec3 sum=c;
    float total=1.;
    vec2 dir=vec2(1,0);
    const mat2 turn=mat2(-.73737,.67549,-.67549,-.73737);
    for(int i=0;i<16;i++){
        vec2 st=clamp(uv+dir*sqrt((float(i)+.5)/16.)*radius/size,vec2(.001),vec2(.999));
        float other=cameraZ(st);
        float w=1.-smoothstep(.027,.32,abs(d-other)/max(d,.2));
        if(factor<0.)w=mix(.17,1.,w);
        sum+=w*texture(source,st).rgb;
        total+=w;dir=turn*dir;
    }
    return mix(c,sum/total,smoothstep(.48,1.71,radius));
}
vec3 debugSurface(vec3 value,float depth,float occlusion){
    if(diagnostic==1)return pow(max(vec3(0),value),vec3(.4545));
    if(diagnostic==4)return vec3(1.-clamp(log2(1.+depth)/6.,0.,1.));
    if(diagnostic==5)return vec3(occlusion);
    return value;
}
