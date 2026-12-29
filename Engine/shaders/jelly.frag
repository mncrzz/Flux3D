#version 330 core
out vec4 FragColor;

in vec3 FragPos;
in vec3 Normal;
in vec2 TexCoords;
in vec4 FragPosLightSpace;

uniform vec3 lightPos;
uniform vec3 viewPos;
uniform vec3 lightColor;
uniform float lightIntensity;

uniform int uNumLights;
uniform int uLightType[8];
uniform vec3 uLightPos[8];
uniform vec3 uLightDir[8];
uniform vec3 uLightColor[8];
uniform float uLightIntensity[8];
uniform float uLightRange[8];
uniform float uLightSpotCos[8];

uniform vec3 albedo;
uniform float roughness;
uniform float metallic;
uniform vec3 emissionColor;
uniform float emissionStrength;
uniform vec2 uvTiling;
uniform bool hasAlbedoMap;
uniform sampler2D albedoMap;

uniform float opacity;
uniform float sssStrength;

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

vec3 EvalJellyLight(vec3 N, vec3 V, vec3 baseCol, vec3 L, vec3 radiance, float shadowFactor)
{
    vec3 H = normalize(L + V);
    float wrapNdotL = clamp((dot(N, L) + 0.45) / 1.45, 0.0, 1.0);
    float specPower = mix(240.0, 20.0, clamp(roughness, 0.03, 1.0));
    float specNorm = (specPower + 8.0) / 25.1327;
    float spec = pow(max(dot(N, H), 0.0), specPower) * specNorm * 0.45;

    // Backlit subsurface scattering glow inside gelatin core
    vec3 backDir = normalize(L + N * 0.42);
    float sss = pow(clamp(dot(V, -backDir), 0.0, 1.0), 2.8) * sssStrength;

    vec3 body = baseCol * (wrapNdotL * 0.65 + sss * 1.15) * (1.0 - shadowFactor * 0.75);
    vec3 wetHighlight = vec3(1.0) * spec * (1.0 - shadowFactor);
    return (body + wetHighlight) * radiance;
}

void main()
{
    vec2 uv = TexCoords * uvTiling;
    vec3 N = normalize(Normal);
    if (!gl_FrontFacing) N = -N;

    vec3 baseCol = albedo;
    if (hasAlbedoMap)
    {
        baseCol *= pow(texture(albedoMap, uv).rgb, vec3(2.2));
    }

    vec3 V = normalize(viewPos - FragPos);
    vec3 L = normalize(lightPos - FragPos);
    float dist = length(lightPos - FragPos);
    float attenuation = 1.0 / (1.0 + 0.012 * dist + 0.0015 * dist * dist);

    float shadow = ShadowCalculation(FragPosLightSpace, N, L);

    float NdotV = max(dot(N, V), 0.0);
    float fresnel = pow(1.0 - NdotV, 3.0);

    vec3 color = vec3(0.28, 0.32, 0.38) * baseCol;
    color += EvalJellyLight(N, V, baseCol, L, lightColor * lightIntensity * attenuation, shadow);

    int count = clamp(uNumLights, 0, 8);
    for (int i = 0; i < count; ++i)
    {
        vec3 liDir;
        float atten = 1.0;
        if (uLightType[i] == 1)
        {
            liDir = normalize(-uLightDir[i]);
        }
        else
        {
            vec3 toL = uLightPos[i] - FragPos;
            float d = length(toL);
            liDir = toL / max(d, 0.0001);
            float rangeFalloff = clamp(1.0 - (d / max(uLightRange[i], 0.1)), 0.0, 1.0);
            atten = (rangeFalloff * rangeFalloff) / (1.0 + 0.05 * d + 0.01 * d * d);
            if (uLightType[i] == 2)
            {
                float theta = dot(liDir, normalize(-uLightDir[i]));
                atten *= smoothstep(uLightSpotCos[i] - 0.08, uLightSpotCos[i] + 0.05, theta);
            }
        }
        color += EvalJellyLight(N, V, baseCol, liDir, uLightColor[i] * uLightIntensity[i] * atten, 0.0);
    }

    // Wet Fresnel rim tint + optional emissive glow
    color += mix(baseCol * 1.4, vec3(0.95, 0.98, 1.0), 0.55) * fresnel * 0.55;
    color += emissionColor * emissionStrength;

    float alpha = clamp(opacity + fresnel * 0.25, 0.12, 0.99);
    FragColor = vec4(color, alpha);
}
