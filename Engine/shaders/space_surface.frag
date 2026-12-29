#version 330 core
out vec4 FragColor;

in vec3 FragPos;
in vec3 fxLocalPosition;
in vec3 Normal;
in vec2 TexCoords;
in vec4 FragPosLightSpace;

// Main shadow-casting star light
uniform vec3 lightPos;
uniform vec3 viewPos;
uniform vec3 lightColor;
uniform float lightIntensity;

// Up to 8 additional LightComponents
uniform int uNumLights;
uniform int uLightType[8];       // 0 = Point, 1 = Directional, 2 = Spot
uniform vec3 uLightPos[8];
uniform vec3 uLightDir[8];
uniform vec3 uLightColor[8];
uniform float uLightIntensity[8];
uniform float uLightRange[8];
uniform float uLightSpotCos[8];

uniform vec3 albedo;
uniform float decalOpacity;
uniform float roughness;
uniform int diagnostic;
uniform bool materialPreview;
uniform float metallic;
uniform vec3 emissionColor;
uniform float emissionStrength;
uniform vec2 uvTiling;
uniform bool hasAlbedoMap;
uniform bool packedPbr;
uniform sampler2D albedoMap;
uniform bool hasNormalMap;
uniform sampler2D normalMap;
uniform bool hasRoughnessMap;
uniform sampler2D roughnessMap;

uniform bool shadowsEnabled;
uniform sampler2D shadowMap;

// Receiver-plane PCF. Every comparison uses the receiver depth at the
// actual sample centre. A single depth for a whole kernel creates stripes
// when the light matrix projects a sloping triangle onto a depth texel.
float ShadowCalculation(vec4 h,vec3 norm,vec3 lightDir){
    if(!shadowsEnabled)return 0.;
    vec3 p=h.xyz/h.w*.5+.5;
    vec2 resolution=vec2(textureSize(shadowMap,0));
    vec2 pixel=p.xy*resolution-.5;
    vec3 dx=dFdx(vec3(pixel,p.z)),dy=dFdy(vec3(pixel,p.z));
    float determinant=dx.x*dy.y-dx.y*dy.x;
    vec2 slope=vec2(0);
    if(abs(determinant)>1e-8){
        slope=vec2(dx.z*dy.y-dy.z*dx.y,dx.x*dy.z-dy.x*dx.z)/determinant;
    }
    if(any(lessThanEqual(p,vec3(0))) || any(greaterThanEqual(p,vec3(1))))return 0.;
    slope=clamp(slope,vec2(-.006),vec2(.006));
    vec2 centre=floor(pixel+.5);
    float tilt=1.-clamp(dot(norm,lightDir),0.,1.);
    float bias=.000024+min(length(slope)*.21,.00069)+.000056*tilt;
    vec2 delta=centre-pixel;
    float sum=0.,weight=0.;
    for(int y=-2;y<=2;++y)for(int x=-2;x<=2;++x){
        vec2 shift=delta+vec2(x,y);
        vec2 b=max(vec2(0),vec2(2.42)-abs(shift));
        float w=b.x*b.y;
        vec2 sampleUV=(centre+vec2(x,y)+.5)/resolution;
        float blocker=textureLod(shadowMap,sampleUV,0.).x;
        float gap=p.z+dot(shift,slope)-bias-blocker;
        sum+=w*smoothstep(0.,max(.000017,bias*.6),gap);
        weight+=w;
    }
    vec2 edge=min(p.xy,1.-p.xy)*resolution;
    float fade=smoothstep(.5,8.,min(edge.x,edge.y))*smoothstep(0.,.03,min(p.z,1.-p.z));
    return fade*sum/max(weight,.001);
}

vec3 PerturbNormal(vec3 N, vec3 pos, vec2 uv)
{
    vec3 tangentNormal = texture(normalMap, uv).xyz * 2.0 - 1.0;
    vec3 Q1 = dFdx(pos);
    vec3 Q2 = dFdy(pos);
    vec2 st1 = dFdx(uv);
    vec2 st2 = dFdy(uv);
    float det=st1.x*st2.y-st1.y*st2.x;
    vec3 axis=Q1*st2.y-Q2*st1.y;
    axis-=dot(axis,N)*N;
    if(abs(det)<1.e-11 || dot(axis,axis)<1.e-17)return N;
    vec3 T = normalize(axis)*sign(det);
    vec3 B = normalize(cross(N,T))*sign(det);
    mat3 TBN = mat3(T, B, N);
    return normalize(TBN * tangentNormal);
}

const float pi=3.141592654;
// Cook-Torrance, isotropic GGX with height-correlated Smith visibility.
vec3 EvalLight(vec3 N,vec3 V,vec3 base,float rough,float metal,vec3 L,vec3 power){
    float nl=max(dot(N,L),0.);
    if(nl<=0.)return vec3(0);
    vec3 H=(V+L)*inversesqrt(max(dot(V+L,V+L),1.e-9));
    float nv=max(dot(N,V),.0001),nh=max(dot(N,H),0.);
    float a=max(.0036,rough*rough),a2=a*a;
    float f=nh*nh*(a2-1.)+1.;
    float D=a2/(pi*f*f);
    float ggxV=nl*sqrt(nv*nv*(1.-a2)+a2);
    float ggxL=nv*sqrt(nl*nl*(1.-a2)+a2);
    float Vis=.5/max(ggxV+ggxL,1.e-5);
    vec3 F0=mix(vec3(.04),base,metal);
    vec3 F=F0+(1.-F0)*pow(clamp(1.-dot(V,H),0.,1.),5.);
    vec3 fd=(1.-metal)*(1.-F)*base/pi;
    return (fd+D*Vis*F)*power*nl;
}

uniform int illumination;
uniform samplerCube skyRadiance;
uniform float skyMaxLod;
uniform vec3 probeCenter,probeLower,probeUpper;
uniform bool localTorch;
uniform mat4 torchVP;
uniform vec3 torchPosition,torchDirection;
uniform sampler2D torchDepth;
vec3 localReflection(vec3 dir,float rough){
    vec3 q=dir;
    if(all(greaterThan(FragPos,probeLower-.02)) && all(lessThan(FragPos,probeUpper+.02))){
        vec3 t=max((probeUpper-FragPos)/(dir+1.e-7),(probeLower-FragPos)/(dir+1.e-7));
        q=FragPos+dir*min(t.x,min(t.y,t.z))-probeCenter;
    }
    return textureLod(skyRadiance,q,clamp(rough*(6.+rough*2.),0.,8.)).rgb;
}
vec3 localIrradiance(vec3 n){
    // Integrate a broad cosine-weighted lobe from the filtered room capture.
    vec3 a=normalize(cross(n,abs(n.y)<.94?vec3(0,1,0):vec3(1,0,0)));
    vec3 b=cross(n,a);
    vec3 sum=textureLod(skyRadiance,n,7.).rgb*2.;
    sum+=textureLod(skyRadiance,n+a,6.8).rgb+textureLod(skyRadiance,n-a,6.8).rgb;
    sum+=textureLod(skyRadiance,n+b,6.8).rgb+textureLod(skyRadiance,n-b,6.8).rgb;
    return max(vec3(.002,.003,.004),sum/6.);
}
vec3 torchLight(vec3 N,vec3 V,vec3 base,float rough,float metal){
    vec3 delta=torchPosition-FragPos;
    float d=length(delta);
    vec3 L=delta/max(d,.001);
    float spot=dot(-L,torchDirection);
    if(spot<.86 || d>25.)return vec3(0);
    vec4 clip=torchVP*vec4(FragPos+normalize(Normal)*max(.0027,.00175*d),1.);
    vec3 coord=clip.xyz/clip.w*.5+.5;
    float factor=smoothstep(.86,.939,spot)*.082+smoothstep(.963,.998,spot)*.93;
    factor+=.045*exp(-abs(spot-.951)*160.);
    vec2 px=1./vec2(textureSize(torchDepth,0));
    float visibility=0.;
    for(int y=-1;y<=1;++y)for(int x=-1;x<=1;++x)
        visibility+=step(coord.z-.000012,textureLod(torchDepth,coord.xy+px*vec2(x,y),0.).r);
    return EvalLight(N,V,base,rough,metal,L,vec3(8.7,9.,9.2)*pi*factor*visibility/(9.*(d*d+.21)));
}
float strip(vec3 d,vec3 n,vec2 size,float blur){
    float z=dot(d,n);
    if(z<=.01)return 0.;
    vec3 x=normalize(cross(vec3(0,1,0),n));
    vec2 p=abs(vec2(dot(d,x),dot(d,cross(n,x)))/z);
    vec2 weight=1.-smoothstep(size-vec2(blur),size+vec2(blur),p);
    return weight.x*weight.y*size.x*size.y/((size.x+blur*.45)*(size.y+blur*.45));
}
vec3 environmentLobe(vec3 direction,float r){
    if(illumination==1)return textureLod(skyRadiance,direction,r*skyMaxLod).rgb;
    float v=smoothstep(-.4,.75,direction.y);
    if(illumination==2){
        vec3 studio=mix(vec3(.112,.101,.091),vec3(.385,.423,.498),v);
        float b=.015+r*r*1.35;
        studio+=vec3(3.9,3.54,3.11)*strip(direction,normalize(vec3(-.84,.71,.22)),vec2(.49,.85),b);
        studio+=vec3(1.6,1.94,2.4)*strip(direction,normalize(vec3(.44,.25,-.8)),vec2(.155,.78),b);
        studio+=vec3(1.5)*strip(direction,normalize(vec3(.27,.98,.14)),vec2(.82,.22),b);
        return studio;
    }
    return mix(vec3(.128,.16,.218),vec3(.36,.411,.489),v);
}
vec3 indirect(vec3 N,vec3 V,vec3 albedo,float r,float metal){
    vec3 f0=mix(vec3(.04),albedo,metal);
    float nv=clamp(dot(N,V),.0001,1.);
    vec3 R=reflect(-V,N);
    vec3 ambient=illumination==3?localIrradiance(N):environmentLobe(N,1.);
    vec3 radiance=illumination==3?localReflection(R,r):environmentLobe(R,r);
    // Two-term approximation of the environment BRDF integral.
    vec4 p=r*vec4(-1.,-.0275,-.572,.022)+vec4(1.,.0425,1.04,-.04);
    float w=min(p.x*p.x,exp2(-9.28*nv))*p.x+p.y;
    vec2 ab=vec2(-1.04,1.04)*w+p.zw;
    vec3 F=f0+(max(vec3(1.-r),f0)-f0)*pow(1.-nv,5.);
    return ambient*albedo*(1.-metal)*(1.-F)+radiance*max(vec3(0.),f0*ab.x+ab.y);
}
vec3 fxBase(vec2 st){
    if(!hasAlbedoMap)return albedo;
    vec3 sampleColor=texture(albedoMap,st).rgb;
    return albedo*(packedPbr?sampleColor:pow(sampleColor,vec3(2.2)));
}
// FLUX_GRAPH_DECLARATIONS
void main()
{
    if(decalOpacity>0.){
        vec2 p=fxLocalPosition.xz*2.;
        float radius=length(p);
        float coverage=1.-smoothstep(.72,1.,radius);
        vec4 paint=hasAlbedoMap?texture(albedoMap,TexCoords):vec4(vec3(.29+.71*smoothstep(.35,.68,radius)),coverage);
        FragColor=vec4(paint.rgb*albedo,paint.a*decalOpacity);
        return;
    }
    vec2 uv = TexCoords * uvTiling;
    vec3 N = normalize(Normal);
    if (hasNormalMap)
    {
        N = PerturbNormal(N, FragPos, uv);
    }

    vec3 baseAlbedo=fxBase(uv);
    vec3 orm=vec3(1.);
    float rough = roughness;
    if (hasRoughnessMap)
    {
        vec3 sampleData=texture(roughnessMap,uv).rgb;
        orm=packedPbr?sampleData:vec3(1.,sampleData.r,1.);
        rough=clamp(roughness*orm.g,.04,1.);
    }

    vec3 V = normalize(viewPos - FragPos);
    float matMetal=metallic*orm.b;
    vec3 matGlow=emissionColor*emissionStrength;
    // FLUX_GRAPH_EVALUATE
    float dist = max(length(lightPos-FragPos),1.e-5);
    vec3 L = illumination==3?normalize(lightPos):(lightPos-FragPos)/dist;
    float attenuation = illumination==3?1.:1.0 / (1.0 + 0.012 * dist + 0.0015 * dist * dist);

    float shadow = ShadowCalculation(FragPosLightSpace, normalize(Normal), L);
    vec3 dx=dFdx(N),dy=dFdy(N);
    rough=clamp(sqrt(rough*rough+min(.055,.175*(dot(dx,dx)+dot(dy,dy)))),.06,1.);
    vec3 ambient = indirect(N,V,baseAlbedo,rough,matMetal);
    vec3 color = ambient*orm.r;
    color += (1.0 - shadow) * EvalLight(N, V, baseAlbedo, rough, matMetal, L, lightColor * lightIntensity * attenuation);

    if(illumination==3 && localTorch)color+=torchLight(N,V,baseAlbedo,rough,matMetal);
    // Additional LightComponents (up to 8)
    int count = clamp(uNumLights, 0, 8);
    for (int i = 0; i < count; ++i)
    {
        vec3 liDir;
        float atten = 1.0;
        if (uLightType[i] == 1) // Directional
        {
            liDir = normalize(-uLightDir[i]);
            if(illumination==3)atten=.22*pi;
        }
        else
        {
            vec3 toL = uLightPos[i] - FragPos;
            float d = length(toL);
            liDir = toL / max(d, 0.0001);
            float rangeFalloff = clamp(1.0 - (d / max(uLightRange[i], 0.1)), 0.0, 1.0);
            atten = (rangeFalloff * rangeFalloff) / (1.0 + 0.05 * d + 0.01 * d * d);

            if(illumination==3){
                float q=clamp(1.-d*d/max(uLightRange[i]*uLightRange[i],1.e-5),0.,1.);
                atten=pi*q*q/(d*d+.083);
            }
            if (uLightType[i] == 2) // Spot
            {
                float theta = dot(liDir, normalize(-uLightDir[i]));
                float cone = smoothstep(uLightSpotCos[i] - 0.08, uLightSpotCos[i] + 0.05, theta);
                atten *= illumination==3?smoothstep(uLightSpotCos[i],1.,theta):cone;
            }
        }
        color += EvalLight(N, V, baseAlbedo, rough, matMetal, liDir, uLightColor[i] * uLightIntensity[i] * atten);
    }

    color+=matGlow;

    if(diagnostic>0)color=diagnostic==1?baseAlbedo:diagnostic==2?N*.5+.5:diagnostic==3?vec3(rough):vec3(1.);
    if(materialPreview){
        vec3 x=max(vec3(0.),color*.92);
        color=pow(clamp((x*(2.51*x+.03))/(x*(2.43*x+.59)+.14),0.,1.),vec3(1./2.2));
    }
    FragColor = vec4(color, 1.0);
}
