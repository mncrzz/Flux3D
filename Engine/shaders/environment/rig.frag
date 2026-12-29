#version 330 core
in vec3 P,N,Q,L;
in vec2 uv,detail;
flat in int surface;
in vec4 prevClip,nowClip;
layout(location=0) out vec4 color;
layout(location=1) out vec4 velocity;
uniform int part;
uniform int diagnostic;
uniform mat4 sunVP;
uniform mat4 handLight;
uniform bool localShadow;
uniform sampler2DShadow shadowMap;
uniform samplerCube probe;
uniform vec3 eye,sunDir,sun,torchDir;
uniform vec4 ignition;
uniform bool torch;
uniform float exterior;
uniform sampler2D leatherBase,leatherN,leatherM,clothBase,clothN,clothM,handDepth;
uniform sampler2D liningBase,liningN,liningM,soleBase,soleN,soleM,wood;
uniform bool scans;
// Blend the three object-space projections before applying the detail
// normal. Positions are measured in mm, so texel density stays consistent
// even on curled fingers, the thumb webbing and the cuff.
vec4 tri(sampler2D tex,vec3 p,vec3 weights){
    return texture(tex,p.zy)*weights.x+texture(tex,p.xz)*weights.y+texture(tex,p.xy)*weights.z;
}
vec3 microNormal(sampler2D tex,vec3 coord,vec3 weights,vec3 localNormal,vec2 bias){
    vec2 a=texture(tex,coord.zy).rg-bias;
    vec2 b=texture(tex,coord.xz).rg-bias;
    vec2 c=texture(tex,coord.xy).rg-bias;
    vec3 surface=weights.x*vec3(0,a.y,a.x)+weights.y*vec3(b.x,0,b.y)+weights.z*vec3(c.x,c.y,0);
    return surface-localNormal*dot(localNormal,surface);
}
const float pi=3.14159265;
float sat(float x){return clamp(x,0.,1.);}
float hash(vec2 p){
    vec3 a=fract(vec3(p.xyx)*vec3(.1031,.11369,.13787));
    a+=dot(a,a.yzx+19.19);
    return fract((a.x+a.y)*a.z);
}
float noise(vec2 p){
    vec2 i=floor(p),f=fract(p);
    f=f*f*(3.-2.*f);
    return mix(mix(hash(i),hash(i+vec2(1,0)),f.x),mix(hash(i+vec2(0,1)),hash(i+1.),f.x),f.y);
}
float handOcclusion(vec3 n){
    if(!localShadow) return 1.;
    vec3 sc=(handLight*vec4(P+n*.00053,1.)).xyz*.5+.5;
    if(any(greaterThan(abs(sc-.5),vec3(.497)))) return 1.;
    vec2 grid=sc.xy*vec2(textureSize(handDepth,0))-.5;
    ivec2 origin=ivec2(floor(grid));
    vec2 f=fract(grid);
    float visibility=0.;
    float bias=.000119+.000164*(1.-sat(dot(n,sunDir)));
    for(int y=-1;y<3;y++) for(int x=-1;x<3;x++){
        vec2 w=max(vec2(0),1.5-abs(vec2(x,y)-f));
        float blocker=texelFetch(handDepth,origin+ivec2(x,y),0).r;
        visibility+=w.x*w.y*step(sc.z-bias,blocker);
    }
    float d=2.+abs(f.x-.5);
    return visibility/(d*(2.+abs(f.y-.5)));
}
float shadow(vec3 n){
    vec4 h=sunVP*vec4(P+n*.002,1);
    vec3 sc=h.xyz/h.w*.5+.5;
    if(any(greaterThan(abs(sc-.5),vec3(.5))))return 1.;
    sc.z-=.000095;
    vec2 stepSize=.94/vec2(textureSize(shadowMap,0));
    return (texture(shadowMap,sc+vec3(stepSize,0))+texture(shadowMap,sc+vec3(-stepSize,0))+
            texture(shadowMap,sc+vec3(stepSize.x,-stepSize.y,0))+
            texture(shadowMap,sc+vec3(-stepSize.x,stepSize.y,0)))*.25;
}
vec3 direct(vec3 n,vec3 v,vec3 l,vec3 base,float r,float metal){
    vec3 h=normalize(v+l);
    float nl=sat(dot(n,l)), nv=max(.02,dot(n,v)), nh=sat(dot(n,h));
    float a=r*r, a2=a*a,k=pow(r+1.,2.)*.125;
    float d=a2/(pi*pow(nh*nh*(a2-1.)+1.,2.)+.000001);
    float g=.25/max(.001,(nl*(1.-k)+k)*(nv*(1.-k)+k));
    vec3 f=mix(vec3(.036),base,metal);
    f+=(1.-f)*pow(1.-sat(dot(v,h)),5.);
    return nl*((1.-metal)*base/pi+g*d*f);
}
// Base colour (linear) and roughness. The slide, woven liner, leather
// reinforcement, anodised edges and brass all have distinct responses.
const vec4 palette[32]=vec4[32](
    vec4(.036,.038,.039,.622),vec4(.049,.054,.064,.446),vec4(.128,.134,.141,.35),
    vec4(.017,.018,.021,.41),vec4(.115,.121,.121,.43),vec4(.47,.49,.5,.195),
    vec4(.037,.038,.036,.71),vec4(.65,.402,.132,.284),vec4(.56,.172,.07,.29),
    vec4(.62,.61,.535,.53),vec4(.81,.256,.036,.5),vec4(.84,.9,.42,.3),
    vec4(.134,.116,.087,.86),vec4(.024,.024,.021,.78),vec4(.037,.038,.034,.64),
    vec4(.065,.074,.061,.88),vec4(.176,.15,.113,.72),vec4(.027,.027,.025,.86),
    vec4(.033,.036,.031,.78),vec4(.068,.206,.23,.145),vec4(.089,.092,.091,.64),
    vec4(.63,.074,.009,.56),vec4(.731,.32,.034,.72),vec4(.631,.599,.518,.71),
    vec4(.21,.194,.172,.86),vec4(.182,.147,.097,.545),vec4(.063,.075,.051,.618),
    vec4(.17,.088,.035,.416),vec4(.43,.227,.146,.466),vec4(.066,.065,.055,.219),
    vec4(.451,.462,.428,.583),vec4(.93,.937,1.,.12));
void main(){
    vec2 motion=.5*(prevClip.xy/max(.01,prevClip.w)-nowClip.xy/max(.01,nowClip.w));
    velocity=vec4(clamp(motion,vec2(-.35),vec2(.35)),prevClip.w,nowClip.w);
    int s=surface;
    vec3 v=normalize(eye-P),n=normalize(N);
    if(dot(n,v)<0.)n=-n;
    vec3 base=palette[s].rgb;
    float r=palette[s].w;
    float m=s==1||s==2||s==4||s==5||s==7||s==8?.844:s==3?.485:s==20?.64:.035;
    float ao=detail.y;
    bool cloth=s>=12 && s<=18;
    bool fabric=s==12 || s==15 || s>=16 && s<=18;
    vec3 ax=abs(normalize(L));
    vec2 q=ax.x>max(ax.y,ax.z)?Q.zy:ax.y>ax.z?Q.xz:Q.xy;
    float f=max(length(dFdx(q)),length(dFdy(q)));
    float sharp=1.-smoothstep(.42,2.4,f);
    float grit=noise(q*3.13)*sharp+.5*(1.-sharp);
    float mask=noise(q*.217+13.)*.65+noise(q*.061)*.35;
    float h=0.;
    if(cloth){
        vec2 st=(s==12?q:uv)*vec2(6.31,7.89);
        if(s==17)st.x*=.36;
        float knit=sin(st.x+sin(st.y)*1.57)*cos(st.y)*sharp;
        float fold=noise(q*.87)*.53+noise(q*.32)*.47;
        h=fabric?.49*knit+.49*grit:grit*.64+.26*noise(q*1.717);
        base*=.676+fold*.49+h*.298;
        if(s==15){
            float stain=noise(q*.027-1.)*.42+noise(q*.0081)*.58;
            base=mix(base,vec3(.039,.042,.032),smoothstep(.43,.64,stain)*.83);
            base=mix(base,vec3(.101,.09,.067),smoothstep(.62,.75,mask)*.41);
        }
        if(s==13||s==14)base*=.74+.48*mask;
        r+=.13*(mask-.5);
        if(s==12){
            float contact=smoothstep(.03,.89,max(uv.x,uv.y));
            float panel=1.-smoothstep(.35,.47,max(uv.x,uv.y));
            base=mix(vec3(.032,.032,.029)*(.64+.83*mask),base,panel);
            if(Q.y>28. && Q.z< -36. && Q.z> -96.) {
                float seam=smoothstep(.72,2.4,abs(Q.y-43.-.44*(-Q.z-53.)));
                base*=.69+.31*seam;
            }
            r=mix(r,.735,contact);
            h=mix(h,.82*grit+.18*noise(q*1.262),contact);
        }
    } else if(s==27) {
        vec2 woodUV=vec2(Q.z,dot(Q.xy,normalize(vec2(.63,.81)))+2.7*sin(Q.z*.026));
        vec3 timber=texture(wood,woodUV*vec2(.00091,.0043)).rgb;
        float ring=noise(woodUV*vec2(.014,.57)+noise(woodUV*.018)*2.1);
        base=vec3(.113,.041,.013)*(.37+timber*2.64)*(.59+ring*.78);
        r=.485+.195*mask;
        h=timber.g*.41+grit*.16+ring*.27;
    } else if(s>=20 && s<25) {
        float rust=noise(q*.032)*.49+noise(q*.226)*.26+noise(q*.0099)*.25;
        float chip=smoothstep(.647,.773,rust+.079*grit);
        base=mix(base*(.49+.71*mask),vec3(.085,.04,.018),chip);
        m=mix(m,.7,chip);
        h=.36*grit+.78*rust;
    } else {
        float hair=noise(q*vec2(.055,4.7));
        float nick=smoothstep(.72,.93,hair)*sharp;
        float grime=noise(q*.534)*.43+noise(q*.057)*.57;
        float rim=sat(detail.x*(.318+mask*.537)+nick*.273);
        if(s<6 || s==7 || s==8 || s==25 || s==26){
            base=mix(base*(.825+.36*grime),vec3(.246,.256,.268),rim*.282);
            r=clamp(r+(grit-.5)*.177+(grime-.5)*.288-rim*.088,.173,.88);
            h=grit*.28+hair*.12;
        }else if(s==6){
            h=.5*grit+.84*noise(q*1.55);
            base*=.6+.66*h;
        }
    }
    if(scans && cloth){
        vec3 w=pow(abs(normalize(L)),vec3(5.3));w/=max(.001,w.x+w.y+w.z);
        bool jacket=s==15 || s==18;
        bool lining=s==12 && max(uv.x,uv.y)<.42 || s==17;
        vec3 st=Q/(jacket?216.5:lining?155.:138.);
        vec4 photos;
        vec3 orm,map;
        if(jacket){
            photos=tri(clothBase,st,w);orm=tri(clothM,st,w).rgb;
            map=microNormal(clothN,st,w,L,vec2(.476,.473));
        }else if(lining){
            photos=tri(liningBase,st,w);orm=tri(liningM,st,w).rgb;
            map=microNormal(liningN,st,w,L,vec2(.5,.503));
        }else if(s==13||s==14||s==17) {
            photos=tri(soleBase,st,w);orm=tri(soleM,st,w).rgb;
            map=microNormal(soleN,st,w,L,vec2(.5));
        }else{
            photos=tri(leatherBase,st,w);orm=tri(leatherM,st,w).rgb;
            map=microNormal(leatherN,st,w,L,vec2(.44,.443));
        }
        float lum=dot(photos.rgb,vec3(.299,.587,.114));
        float avg=jacket?.153:lining?.451:.12;
        base*=clamp(mix(1.,lum/avg,jacket?.53:.84),.41,1.87);
        r=mix(r,orm.g,s==12?.21:.35);
        ao*=.802+.198*orm.r;
        h=.49*h+photos.a*.62;
        vec3 dx=dFdx(Q),dy=dFdy(Q),gx=dFdx(P),gy=dFdy(P);
        float wt=max(1e-12,dot(cross(gx,gy),cross(gx,gy)));
        vec3 bend=cross(gy,cross(gx,gy))*dot(dx,map)+cross(cross(gx,gy),gx)*dot(dy,map);
        n=normalize(n+bend*((jacket?.0022:.0027)/wt));
    }
    // Surface-gradient bump in world space with a pixel footprint fade.
    vec3 px=dFdx(P),py=dFdy(P);
    vec3 u=cross(py,n),w=cross(n,px);
    float det=dot(px,u);
    vec3 slope=sign(det)*(dFdx(h)*u+dFdy(h)*w)/max(abs(det),1.e-12);
    n=normalize(n-slope*(fabric?.000217:s==6?.000265:.000157));
    if(diagnostic>0){
        color=vec4(diagnostic==1?base:diagnostic==2?n*.5+.5:diagnostic==3?vec3(r):vec3(ao),1.);
        return;
    }
    if(cloth){
        r=clamp(r+.067,.716,.954);
        m=0.;
        base*=s==12?1.194:1.034;
    }
    float nv=sat(dot(n,v));
    vec3 R=reflect(-v,n);
    vec3 sky=textureLod(probe,R,clamp(r*7.28,1.,7.)).rgb;
    vec3 hemi=textureLod(probe,n,7.).rgb;
    vec3 bounce=vec3(.094,.108,.13)+vec3(.096,.119,.133)*max(n.y,0.);
    bounce+=min(hemi,vec3(.62))*.612;
    bounce=mix(bounce,vec3(.33,.385,.43)+.4*max(n.y,.0),exterior);
    vec3 fres=mix(vec3(cloth?.018:.034),base,m);
    fres+=(max(vec3((1.-r)*(cloth?.63:1.)),fres)-fres)*pow(1.-nv,5.);
    vec3 c=base*bounce*(1.-m*.723)*ao;
    c+=clamp(sky,vec3(0),vec3(3.))*fres*(1.-r*.41)*ao;
    float lit=shadow(n)*handOcclusion(n);
    c+=sun*direct(n,v,sunDir,base,r,m)*lit*(.27+.73*ao);
    if(cloth)c+=sqrt(base)*pow(1.-nv,3.8)*(s==12?.082:.057)*ao;
    if(torch && part>=2){
        float cone=smoothstep(.82,.98,dot(normalize(P-eye),torchDir));
        c+=direct(n,v,v,base,r,m)*cone*14./(.6+dot(P-eye,P-eye));
    }
    if(ignition.w>.001){
        vec3 delta=ignition.xyz-P;
        c+=direct(n,v,normalize(delta),base,r,m)*vec3(2.97,1.08,.285)*ignition.w*ao/(dot(delta,delta)+.066);
    }
    if(s==11)c+=vec3(.78,1.07,.258);
    if(s==9 && part<21)c+=vec3(.258,.264,.217);
    if(s==31)c+=vec3(3.43,3.98,4.19);
    color=vec4(max(c,vec3(0.)),1.);
}
