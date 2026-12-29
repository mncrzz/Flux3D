#version 330 core
in vec3 P, N, albedoScale, vertexDirection;
in vec3 fxLocalPosition;
in vec2 uv, lightUV;
in vec4 vertexLight;
out vec4 color;

uniform bool useBakedLight;
uniform sampler2D baseMap, normalMap, ormMap, irradianceMap, directionMap;
uniform sampler2D mirrorMap, shadowDepth, paintMap, paintN, grunge, grungeN, signs, brick;
uniform samplerCube room;
uniform sampler2DShadow sunMap, spotMap;
uniform mat4 sunVP, spotVP, mirrorVP;
uniform vec4 ignition;
uniform vec3 camera, sunDir, sun, torchPos, torchDir;
uniform vec3 probeCenter, probeLower, probeUpper;
uniform vec4 coeff;
uniform bool flashlight, reflections, cutWire;
uniform int diagnostic;
uniform mat3 sunNormal;
uniform bool sunShadows;
uniform bool screenReflections;
uniform int kind, pass;
uniform int lightCount;
uniform vec4 liveLights[8],liveDirections[8],liveColors[8];
uniform float time,samplePhase;

const float PI=3.14159265;
float sat(float v){return clamp(v,0.,1.);}
float lum(vec3 c){return dot(c,vec3(.2126,.7152,.0722));}
float hash(vec2 p) {
    vec3 a=fract(vec3(p.xyx)*vec3(.1031,.1030,.0973));
    a+=dot(a,a.yzx+33.33);
    return fract((a.x+a.y)*a.z);
}
float noise(vec2 p) {
    vec2 i=floor(p),f=fract(p);
    f=f*f*(3.-2.*f);
    return mix(mix(hash(i),hash(i+vec2(1,0)),f.x),
               mix(hash(i+vec2(0,1)),hash(i+1.),f.x),f.y);
}
float fractal(vec2 p) {
    mat2 r=mat2(1.71,1.22,-1.22,1.71);
    float n=noise(p)*.54;
    p=r*p+2.7;
    n+=noise(p)*.26;
    p=r*p;
    return n+noise(p)*.136+noise(r*p)*.064;
}
float texDirt(vec2 p) {
    return sat((texture(grunge,p).g-.029)*15.9);
}
vec3 unpackN(vec3 n,float strength) {
    vec2 xy=(n.xy*2.-1.)*strength;
    return normalize(vec3(xy,max(.16,n.z*2.-1.)));
}
mat3 frame(vec3 n,vec2 coord) {
    vec3 dp1=dFdx(P),dp2=dFdy(P);
    vec2 du=dFdx(coord),dv=dFdy(coord);
    vec3 T=dp1*dv.y-dp2*du.y;
    float invDet=du.x*dv.y-du.y*dv.x<0.?-1.:1.;
    T=T*invDet;
    T-=n*dot(n,T);
    if(dot(T,T)<1e-22) T=cross(n,abs(n.y)<.9?vec3(0,1,0):vec3(1,0,0));
    T=normalize(T);
    vec3 B=normalize(cross(n,T));
    B*=dot(B,(dp2*du.x-dp1*dv.x)*invDet)<0.?-1.:1.;
    return mat3(T,B,n);
}

// Search for the blocker, then integrate over a disk subtended by the solar
// radius. This keeps small contacts crisp and softens distant window shadows.
const vec2 disk[12]=vec2[12](
    vec2(.15,.16), vec2(-.31,.19), vec2(-.03,-.43), vec2(.508,-.107),
    vec2(-.49,-.364),vec2(.13,.637),vec2(.47,-.561),vec2(-.744,.044),
    vec2(.657,.496),vec2(-.421,.784),vec2(-.225,-.911),vec2(.98,-.026)
);
float shadow(vec3 n,float nl) {
    vec3 sc=(sunVP*vec4(P+n*(.004+.014*(1.-nl)),1.)).xyz*.5+.5;
    if(min(sc.x,sc.y)<0.001||max(sc.x,sc.y)>.999) return 1.;
    sc.z-=.000018;
    vec2 pixel=1./vec2(textureSize(shadowDepth,0));
    if(pass!=0) return texture(sunMap,sc);
    vec3 plane=sunNormal*n;
    vec2 gradient=clamp(-plane.xy*sign(plane.z)/max(abs(plane.z),.0001),vec2(-3.),vec2(3.));
    float sum=0.,nHit=0.;
    for(int i=0;i<5;i++){
        vec2 st=(floor(sc.xy/pixel+disk[i]*5.)+.5)*pixel;
        float z=texture(shadowDepth,st).r;
        float gap=sc.z+dot(gradient,st-sc.xy)-z;
        if(gap>.00012){sum+=gap;nHit+=1.;}
    }
    float radius=clamp(sum/max(nHit,1.)*133.*.0045,.006,.076);
    vec2 scale=radius/vec2(68.,46.);
    float a=hash(gl_FragCoord.xy)*6.283+samplePhase*2.39996;
    mat2 rot=mat2(cos(a),sin(a),-sin(a),cos(a));
    float result=0.;
    for(int j=0;j<12;j++){
        vec2 delta=(rot*disk[j])*scale;
        float receiver=sc.z+dot(gradient,delta)-.000018;
        result+=texture(sunMap,vec3(sc.xy+delta,receiver));
    }
    return result/12.;
}
vec3 schlick(vec3 f0,float d) {
    return f0+(1.-f0)*pow(1.-sat(d),5.);
}
vec3 brdf(vec3 c,float metal,float r,vec3 n,vec3 v,vec3 l) {
    float nl=sat(dot(n,l));
    float nv=max(.0001,dot(n,v));
    vec3 h=normalize(v+l);
    float nh=sat(dot(n,h));
    float vh=sat(dot(v,h));
    vec3 f=schlick(mix(vec3(.04),c,metal),vh);
    float a2=r*r*r*r;
    float d=nh*nh*(a2-1.)+1.;
    float D=a2/max(1e-7,d*d);
    float gv=nl*sqrt(nv*nv*(1.-a2)+a2);
    float gl=nv*sqrt(nl*nl*(1.-a2)+a2);
    float vis=.5/max(.0001,gv+gl);
    return ((1.-metal)*(1.-f)*c+f*min(72.,D*vis))*nl;
}
vec3 localReflection(vec3 R,float r) {
    if(pass==2) return vec3(0);
    // Intersect the reflected ray with the room of the active capture.
    vec3 q=R;
    if(all(greaterThan(P,probeLower-.02)) && all(lessThan(P,probeUpper+.02))) {
        vec3 t=max((probeUpper-P)/(R+1e-7),(probeLower-P)/(R+1e-7));
        q=P+R*min(t.x,min(t.y,t.z))-probeCenter;
    }
    return textureLod(room,q,clamp(r*(6.+2.*r),0.,8.)).rgb;
}
vec3 torch(vec3 base,float m,float r,vec3 n,vec3 ng,vec3 v) {
    vec3 toLight=torchPos-P;
    float d=length(toLight);
    vec3 l=toLight/max(.001,d);
    float spot=dot(-l,torchDir);
    if(spot<.86 || d>25.) return vec3(0);
    vec4 clip=spotVP*vec4(P+ng*max(.0027,.00175*d),1.);
    vec3 coord=clip.xyz/clip.w*.5+.5;
    coord.z-=.000012;
    float a=smoothstep(.86,.939,spot)*.082+smoothstep(.963,.998,spot)*.93;
    a+=.045*exp(-abs(spot-.951)*160.);
    return brdf(base,m,r,n,v,l)*vec3(8.7,9.,9.2)*texture(spotMap,coord)*a/(d*d+.21);
}

vec3 fxBase(vec2 st){return albedoScale*texture(baseMap,vec2(st.x,1.-st.y)).rgb;}
// FLUX_GRAPH_DECLARATIONS
void main() {
    if(pass==1 && P.y<.001) discard;
    vec3 ng=normalize(N);
    if(!gl_FrontFacing) ng=-ng;
    vec3 v=normalize(camera-P);
    float dist=length(camera-P);
    float nv=sat(dot(ng,v));
    vec4 baked=vertexLight;
    vec3 dominant=vertexDirection;
    if(!useBakedLight) {
        float sky=ng.y*.5+.5;
        baked=vec4(mix(vec3(.048,.040,.034),vec3(.143,.163,.189),sky),1.);
        dominant=vec3(0.,1.,0.);
    } else if(lightUV.x>0.) {
        baked=texture(irradianceMap,lightUV);
        dominant=texture(directionMap,lightUV).rgb*2.-1.;
    }
    vec3 graphEmission=vec3(0.);
#ifdef FX_ENV_GRAPH
    vec3 base=albedoScale,n=ng;
    float r=coeff.x,m=coeff.y,ao=1.,wet=0.,damp=0.;
    {
        vec3 N=ng,V=v,FragPos=P,baseAlbedo=base,matGlow=vec3(0.);
        float rough=r,matMetal=m;
        // FLUX_GRAPH_EVALUATE
        n=N;base=baseAlbedo;r=rough;m=matMetal;graphEmission=matGlow;
    }
#else
    if(kind==8) {
        color=vec4(albedoScale*coeff.w,1.);
        return;
    }
    if(kind==9) {
        vec2 st=vec2(P.x+P.z,P.y);
        float dirt=texDirt(st*.394);
        float drip=fractal(st*vec2(8.,.65));
        float edging=1.-smoothstep(.012,.097,min(min(uv.x,1.-uv.x),min(uv.y,1.-uv.y)));
        float haze=clamp(dirt*.534+drip*.628+edging*.108,0.,1.);
        vec3 reflected=localReflection(reflect(-v,ng),mix(.136,.485,haze));
        float fres=.04+.96*pow(1.-nv,4.);
        vec3 dust=albedoScale*vec3(.296,.368,.376)*(baked.rgb+.237);
        float alpha=sat(.067+haze*haze*.64+fres*.72);
        color=vec4(mix(dust,reflected,sat(fres/alpha)),alpha);
        return;
    }
    vec2 coord=vec2(uv.x,1.-uv.y);
    mat3 tbn=frame(ng,uv);
    vec3 base=albedoScale, nt=vec3(0,0,1);
    float r=coeff.x, m=coeff.y, ao=1., wet=0., damp=0.;
    if(kind==6) {
        vec4 mask=texture(signs,coord);
        vec2 gr=vec2(P.x+P.z,P.y+P.z*.15);
        float dirt=texDirt(gr*vec2(.48,.78));
        if(mask.a<.42 || dirt<.031) discard;
        base*=mask.rgb*(.54+.77*dirt);
    } else if(kind!=13) {
        // Shallow relief on planar mineral surfaces, with a fade at grazing angles.
        vec2 dx=dFdx(coord),dy=dFdy(coord);
        if(pass==0 && (kind==10 || kind==2 || kind==3) && dist<11.) {
            vec3 vt=v*tbn;
            float depth=kind==10?.014:.004;
            vec2 ray=vt.xy*vec2(1,-1)*depth/max(vt.z,.24)*smoothstep(.03,.19,vt.z)
                     *(1.-smoothstep(6.,11.,dist));
            float height=1.;
            vec2 stepUV=ray/8.;
            coord+=ray*(kind==10?.26:.48);
            for(int i=0;i<8;i++){
                float h=textureGrad(baseMap,coord,dx,dy).a;
                if(height<=h) break;
                height-=.125;
                coord-=stepUV;
            }
        }
        vec4 albedo=textureGrad(baseMap,coord,dx,dy);
        if(kind==7) {
            // Thin wire and distant leaves have fractional coverage after
            // minification. Integrate their visibility over consecutive frames.
            float dither=fract(52.982*fract(dot(gl_FragCoord.xy,vec2(.06711056,.00583715)))
                               +samplePhase*.618034);
            float threshold=pass==0?mix(.445,dither,cutWire?.952:.733):.39;
            if(albedo.a<threshold) discard;
        }
        vec3 orm=textureGrad(ormMap,coord,dx,dy).rgb;
        base*=albedo.rgb;
        ao=orm.x;
        r*=orm.y;
        m*=orm.z;
        nt=unpackN(textureGrad(normalMap,coord,dx,dy).rgb,coeff.z);
        vec2 wall=vec2(P.x+P.z,P.y);
        if(kind==4) {
            // Old poured concrete with broad tide marks, gritty dry patches,
            // expansion joints, yellow traffic paint and pools of standing water.
            vec2 q=P.xz;
            vec2 second=mat2(.825,-.565,.565,.825)*q*.248;
            vec3 mottled=texture(grunge,second).rgb;
            float grime=texDirt(q*.102);
            float breakup=fractal(q*.587+1.52);
            float mixB=smoothstep(.421,.73,breakup);
            base=mix(base,mottled,mixB);
            base=mix(base,vec3(lum(base)),.72)*vec3(2.24,2.169,2.091);
            base*=.62+.51*grime+.285*noise(q*1.1);
            vec3 alt=unpackN(texture(grungeN,second).rgb,1.32);
            nt=normalize(mix(nt,alt,mixB*.78));
            // Aggregate, scoring and dark cracks at different physical scales.
            vec2 faultUV=mat2(.907,.421,-.421,.907)*q*.299+vec2(.288,.641);
            vec4 aggregate=texture(paintMap,faultUV);
            vec3 grain=unpackN(texture(paintN,faultUV).rgb,.942);
            float damage=smoothstep(.39,.748,fractal(q*.695-3.31));
            float fissure=1.-smoothstep(.209,.324,aggregate.a);
            float wear=sat(.84*fissure+.32*damage);
            vec4 abrasion=texture(brick,q*.449+7.13);
            float score=1.-smoothstep(.314,.461,abrasion.a);
            vec3 stone=mix(vec3(lum(aggregate.rgb)),aggregate.rgb,.486);
            base=mix(base,stone*1.52,wear*.84);
            base*=1.-.39*fissure-.163*score;
            nt.xy+=grain.xy*(.22+.717*wear);
            nt.xy*=1.243;
            vec2 joint=abs(fract((q+vec2(.123,.484))/vec2(3.125,4.608))-.5)*vec2(3.125,4.608);
            float seam=min(joint.x,joint.y);
            float w=max(.001,.7*fwidth(seam));
            float groove=1.-smoothstep(.004-w,.009+w,seam);
            base*=1.-groove*.76-.144*exp(-46.*seam);
            vec2 edge=abs(abs(q.x+vec2(.49,.39))-vec2(2.3,2.414));
            float paint=1.-smoothstep(.033,.048,edge.x);
            paint*=smoothstep(.335,.478,texDirt(q*.468)*.74+grime*.36)*smoothstep(-14.65,-14.,P.z);
            paint*=smoothstep(.224,.409,abrasion.a-fissure*.151);
            base=mix(base,vec3(.517,.33,.083)*(.432+grime),paint*.794);
            float traceX=q.x+.358+.125*sin(.424*q.y)+.173*sin(.119*q.y);
            float traffic=1.-smoothstep(.083,.138,abs(abs(traceX)-.866));
            traffic*=smoothstep(.25,.762,breakup)*(1.-groove);
            base*=1.-.208*traffic;
            float level=.59*fractal(q*vec2(.513,.379)+vec2(11.,.645))+.295*noise(q*.821)
                       +.115*noise(q*3.4)+(albedo.a-.675)*.612+(grime-.486)*.058;
            vec2 drain=(q-vec2(-.83,4.637))*vec2(.67,.89);
            vec2 channel=(q-vec2(.182,-3.639))*vec2(.808,.64);
            level+=.064*smoothstep(3.4,6.,abs(q.x));
            level-=.126*exp(-dot(drain,drain))+.074*exp(-dot(channel,channel));
            level-=.022*damage+.031*fissure;
            damp=1.-smoothstep(.426,.637,level);
            wet=1.-smoothstep(.393,.43,level);
            r=mix(clamp(r*.863,.59,.94),.339,damp);
            r=mix(r,.069+grime*.041,wet);
            nt.xy*=mix(1.,.026,wet);
            base*=1.-.393*damp-.176*wet;
            nt.xy+=wet*vec2(noise(q*4.2+time*.13)-.5,noise(q*3.9-time*.13)-.5)*.004;
        } else if(kind==2 || kind==3 || kind==10 || kind==1) {
            float gx=abs(ng.y)>.57?P.x:wall.x;
            vec2 q=vec2(gx,abs(ng.y)>.57?P.z:wall.y);
            float grime=texDirt(q*vec2(.277,.246));
            float leaks=fractal(q*vec2(4.56,.369)+vec2(7.21,0));
            float patches=fractal(q*.65+4.18);
            float wear=.57*patches+.235*grime+.195*leaks;
            if(kind==2 || kind==3) {
                base=mix(base,vec3(lum(base)),.805)*vec3(1.48,1.492,1.419);
                float y=P.y+(noise(q*82.)-.5)*.023;
                vec2 secondary=coord*1.281+vec2(.6,.11);
                vec4 coat=texture(paintMap,secondary);
                float paint=1.-smoothstep(1.441,1.456,y);
                paint=max(paint,1.-smoothstep(.015,.021,abs(y-1.534)));
                paint*=smoothstep(.245,.39,wear+(coat.a-.53)*.232);
                vec3 turquoise=mix(coat.rgb,vec3(lum(coat.rgb)),.367)*vec3(.665,1.109,1.635);
                base=mix(base,turquoise,paint);
                nt=normalize(mix(nt,unpackN(texture(paintN,secondary).rgb,1.54),paint*.84));
                if(kind==2) {
                    float missing=1.-smoothstep(.227,.267,wear-.106*exp(-P.y*.96));
                    base=mix(base,texture(brick,coord*1.63).rgb,missing);
                }
                base*=1.-.317*smoothstep(.581,.787,leaks);
                base*=mix(.344,1.,smoothstep(.0,.48+patches*.68,P.y));
            } else if(kind==10) {
                base*=vec3(1.1,1.066,1.00);
                r=max(r,.68);
            }
            if(abs(ng.y)<.3){
                // Vertical water streaks collect under sills and along the
                // plinth. The edge roughness is driven by the scanned surface.
                float sill=abs(P.x)>11.8 && P.x<12.5?.898:1.021;
                float age=fractal(q*vec2(11.9,.648)+.5);
                float stain=smoothstep(.505,.715,age*.681+leaks*.319);
                float below=sat(1.-abs(P.y-sill+.253)*1.46);
                float eaves=exp(-abs(P.y-4.486)*1.68);
                float baseDirt=1.-smoothstep(.019,.267+.606*leaks,P.y);
                base*=1.-stain*(.094+.268*below+.227*eaves)-.203*baseDirt;
                base*=mix(vec3(1),vec3(.763,.808,.676),baseDirt*stain);
            }
            base*=clamp(.596+wear*.746,.42,1.25);
        } else if(kind==5 || kind==12) {
            float grit=texDirt(vec2(P.x+P.z,P.y+P.z*.19)*.64);
            m=max(m,coeff.y*(.65+.35*grit));
            if(kind==12) {
                vec2 q=vec2(P.x+P.z,P.y);
                float line=step(.49,fract((q.x-q.y)*3.3));
                base=mix(base,mix(vec3(.031,.029,.022),vec3(.71,.431,.044),line),smoothstep(.099,.32,grit));
            }
            base*=.775+grit*.414;
        } else if(kind==14) {
            vec2 q=P.xz;
            float wear=fractal(q*.333);
            float dirt=texDirt(q*.202);
            vec2 damaged=mat2(.69,.724,-.724,.69)*q*.261;
            vec4 worn=texture(paintMap,damaged);
            float pit=1.-smoothstep(.193,.327,worn.a);
            float faded=smoothstep(.446,.746,wear);
            base=mix(base,worn.rgb,.411*faded+.393*pit);
            base*=.622+.317*wear+.219*dirt-.29*pit;
            nt.xy+=unpackN(texture(paintN,damaged).rgb,.49).xy*(faded+pit);
            float wall=1.-smoothstep(.1,1.02+wear,abs(q.y+15.149));
            float patch=smoothstep(.476,.743,fractal(q*.426+.243)+.031*dirt);
            base*=1.-.32*wall-.285*patch;
            r=mix(r,.448,.761*patch);
            float guides=1.-smoothstep(.031,.063,abs(abs(q.x+.866)-2.336));
            guides*=smoothstep(-24.,-21.91,q.y)*(1.-smoothstep(-16.5,-15.91,q.y));
            base=mix(base,vec3(.463,.34,.154),guides*smoothstep(.69,.998,dirt+.149)*.47);
        }
    }

    r=clamp(r,.056,1.);
    m=sat(m);
    vec3 n=normalize(tbn*nt);
#endif
    if(dot(n,v)<0.) n=normalize(n+ng*(-dot(n,v)+.01));
    float nl=dot(ng,sunDir);
    if(diagnostic>0){
        vec3 raw=diagnostic==1?base:diagnostic==2?n*.5+.5:diagnostic==3?vec3(r):vec3(ao);
        color=vec4(raw,1.);return;
    }
    float visibility=nl>.001?(sunShadows?shadow(ng,nl):1.):0.;
    // Directional irradiance accounts for the tilt of texture normals relative
    // to the actual hemisphere sampled by the baker.
    float directional=clamp(1.+1.72*dot(dominant,n-ng),.31,1.89);
    vec3 incident=max(baked.rgb,vec3(.002,.003,.004))*directional;
    incident*=vec3(1.11,1.19,1.25);
    vec3 result=base*(1.-m)*incident*ao+graphEmission;
    if(visibility>0.) result+=brdf(base,m,r,n,v,sunDir)*sun*visibility;
    if(kind==7 && !cutWire) result+=base*max(0.,-nl)*sun*.135;
    if(flashlight) result+=torch(base,m,r,n,ng,v);
    if(ignition.w>.002){
        vec3 delta=ignition.xyz-P;
        float sq=dot(delta,delta);
        result+=brdf(base,m,r,n,v,normalize(delta))*vec3(3.43,1.42,.51)*ignition.w/(sq+.055);
    }
    for(int i=0;i<lightCount;i++){
        vec3 delta=liveLights[i].xyz-P;
        float d2=max(dot(delta,delta),.001);
        vec3 l=delta*inversesqrt(d2);
        float falloff=sat(1.-d2/(liveLights[i].w*liveLights[i].w));
        float power=falloff*falloff/(d2+.083);
        if(liveColors[i].w==1.) { l=-liveDirections[i].xyz; power=.22; }
        if(liveColors[i].w==2.) power*=smoothstep(liveDirections[i].w,1.,dot(-l,liveDirections[i].xyz));
        if(power>0.) result+=brdf(base,m,r,n,v,l)*liveColors[i].rgb*power;
    }
    vec3 R=reflect(-v,n);
    vec3 F0=mix(vec3(mix(.038,.021,wet)),base,m);
    vec3 fres=F0+(max(vec3(1.-r),F0)-F0)*pow(1.-sat(dot(n,v)),5.);
    vec3 refl=localReflection(R,r);
    if(kind==4 && reflections && pass==0) {
        vec4 proj=mirrorVP*vec4(P,1);
        vec2 st=proj.xy/proj.w*.5+.5;
        vec2 uvR=st+n.xz*mix(.286,.584,wet);
        vec2 border=min(uvR,1.-uvR);
        float confidence=smoothstep(.002,.035,min(border.x,border.y));
        float lod=mix(clamp(7.85*r,2.5,6.),.61,wet);
        vec3 mirror=textureLod(mirrorMap,uvR,lod).rgb;
        refl=mix(refl,mirror,(.865+wet*.135)*confidence);
        fres*=.53+.47*damp;
    }
    float specOcclusion=clamp(baked.a*1.38,.05,1.)*ao;
    if(kind!=4) refl*=clamp(lum(baked.rgb)*5.34,.075,1.2);
    result+=refl*fres*specOcclusion*(1.-.56*r);
    // HDR alpha carries the screen-space reflection mask.
    float reflectionMask=screenReflections?(1.-smoothstep(.2,.52,r))*max(m,kind==4?wet:.21):0.;
    color=vec4(max(vec3(0),result),1.-.55*reflectionMask);
}
