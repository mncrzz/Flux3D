#version 330 core
out vec4 FragColor;
in vec2 TexCoords;

uniform sampler2D sceneColor;
uniform sampler2D volumetricTex;
uniform sampler2D depthTex;
uniform float exposure;
uniform float vignetteStrength;
uniform float fisheye;
uniform float chromaticAberration;
uniform float filmGrain;
uniform float bloomIntensity;
uniform float bloomThreshold;
uniform float contrast;
uniform float saturation;
uniform vec3 colorTint;
uniform float pixelSize;
uniform float scanlines;
uniform float letterbox;
uniform float nightVision;
uniform float sharpen;
uniform float radialBlur;
uniform float uTime;
uniform bool volumetricEnabled;
uniform bool fxaaEnabled;
uniform bool ssaoEnabled;
uniform float ssaoRadius;
uniform float ssaoIntensity;
uniform float nearPlane;
uniform float farPlane;
uniform mat4 inverseProjection,projectionMatrix;
uniform bool isOrtho;
#include "camera.glsl"

float LinearizeDepth(float d)
{
    float z = d * 2.0 - 1.0;
    return (2.0 * nearPlane * farPlane) / max(0.001, (farPlane + nearPlane - z * (farPlane - nearPlane)));
}

float cameraZ(vec2 uv){
    float z=texture(depthTex,uv).r;
    return isOrtho?mix(nearPlane,farPlane,z):LinearizeDepth(z);
}
vec3 reconstruct(vec2 uv){
    vec4 p=inverseProjection*vec4(uv*2.-1.,texture(depthTex,uv).x*2.-1.,1.);
    return p.xyz/p.w;
}
float CalcSSAO(vec2 uv){
    vec2 px=1./vec2(textureSize(depthTex,0));
    vec3 p=reconstruct(uv);
    if(-p.z>farPlane*.994 || -p.z>90.)return 1.;
    vec3 a=reconstruct(uv+vec2(px.x,0))-p,b=p-reconstruct(uv-vec2(px.x,0));
    vec3 c=reconstruct(uv+vec2(0,px.y))-p,d=p-reconstruct(uv-vec2(0,px.y));
    vec3 n=normalize(cross(abs(a.z)<abs(b.z)?a:b,abs(c.z)<abs(d.z)?c:d));
    if(n.z<0.)n=-n;
    float angle=6.283*fract(52.982*fract(dot(floor(gl_FragCoord.xy),vec2(.06711056,.00583715))));
    vec2 dir=vec2(cos(angle),sin(angle));
    float radius=clamp(ssaoRadius,.03,3.);
    vec2 kernel=.5*vec2(projectionMatrix[0][0],projectionMatrix[1][1])*radius/(isOrtho?1.:max(.1,-p.z));
    float occ=0.;
    for(int i=0;i<16;i++){
        float u=(float(i)+1.)*.0625;
        dir=mat2(-.73737,.67549,-.67549,-.73737)*dir;
        vec3 delta=reconstruct(uv+kernel*u*dir)-p;
        float dist=max(.00001,length(delta));
        float bias=max(.003,-p.z*.00065);
        float horiz=max(0.,(dot(n,delta)-bias)/dist-.063);
        occ+=horiz*(1.-smoothstep(.05*radius,radius,dist));
    }
    return clamp(1.-ssaoIntensity*occ*.213,.22,1.);
}

vec3 ACESFilm(vec3 x)
{
    float a = 2.51;
    float b = 0.03;
    float c = 2.43;
    float d = 0.59;
    float e = 0.14;
    return clamp((x * (a * x + b)) / (x * (c * x + d) + e), 0.0, 1.0);
}

vec3 SampleVolumetricSmooth(vec2 uv)
{
    vec2 texel = 1.0 / textureSize(volumetricTex, 0);
    vec3 sum = vec3(0.0);
    for (int x = -1; x <= 1; ++x)
    {
        for (int y = -1; y <= 1; ++y)
        {
            sum += texture(volumetricTex, uv + vec2(x, y) * texel).rgb;
        }
    }
    return sum / 9.0;
}

float Luma(vec3 c)
{
    return dot(c, vec3(0.299, 0.587, 0.114));
}

vec3 SampleSceneFXAA(vec2 uv)
{
    vec3 rgbM = texture(sceneColor, uv).rgb;
    if (!fxaaEnabled) return rgbM;

    vec2 invRes = 1.0 / textureSize(sceneColor, 0);
    vec3 rgbNW = texture(sceneColor, uv + vec2(-1.0, -1.0) * invRes).rgb;
    vec3 rgbNE = texture(sceneColor, uv + vec2( 1.0, -1.0) * invRes).rgb;
    vec3 rgbSW = texture(sceneColor, uv + vec2(-1.0,  1.0) * invRes).rgb;
    vec3 rgbSE = texture(sceneColor, uv + vec2( 1.0,  1.0) * invRes).rgb;

    float lumaM  = Luma(rgbM);
    float lumaNW = Luma(rgbNW);
    float lumaNE = Luma(rgbNE);
    float lumaSW = Luma(rgbSW);
    float lumaSE = Luma(rgbSE);

    float lumaMin = min(lumaM, min(min(lumaNW, lumaNE), min(lumaSW, lumaSE)));
    float lumaMax = max(lumaM, max(max(lumaNW, lumaNE), max(lumaSW, lumaSE)));

    vec2 dir;
    dir.x = -((lumaNW + lumaNE) - (lumaSW + lumaSE));
    dir.y =  ((lumaNW + lumaSW) - (lumaNE + lumaSE));

    float dirReduce = max((lumaNW + lumaNE + lumaSW + lumaSE) * 0.03125, 0.0078125);
    float rcpDirMin = 1.0 / (min(abs(dir.x), abs(dir.y)) + dirReduce);
    dir = clamp(dir * rcpDirMin, vec2(-8.0), vec2(8.0)) * invRes;

    vec3 rgbA = 0.5 * (
        texture(sceneColor, uv + dir * (1.0 / 3.0 - 0.5)).rgb +
        texture(sceneColor, uv + dir * (2.0 / 3.0 - 0.5)).rgb
    );
    vec3 rgbB = rgbA * 0.5 + 0.25 * (
        texture(sceneColor, uv + dir * -0.5).rgb +
        texture(sceneColor, uv + dir *  0.5).rgb
    );

    float lumaB = Luma(rgbB);
    return (lumaB < lumaMin || lumaB > lumaMax) ? rgbA : rgbB;
}

vec2 DistortUV(vec2 uv, float k)
{
    if (abs(k) < 0.0001) return uv;
    vec2 c = uv * 2.0 - 1.0;
    float r2 = dot(c, c);
    c *= (1.0 + k * r2);
    return c * 0.5 + 0.5;
}

vec3 SampleChromatic(vec2 dUv)
{
    if (chromaticAberration <= 0.00001)
    {
        return SampleSceneFXAA(dUv);
    }

    vec2 dir = dUv - vec2(0.5);
    vec2 uvR = clamp(dUv + dir * chromaticAberration, vec2(0.0), vec2(1.0));
    vec2 uvB = clamp(dUv - dir * chromaticAberration, vec2(0.0), vec2(1.0));

    float r = SampleSceneFXAA(uvR).r;
    float g = SampleSceneFXAA(dUv).g;
    float b = SampleSceneFXAA(uvB).b;
    return vec3(r, g, b);
}

vec3 SampleBloom(vec2 uv)
{
    vec2 texel = (1.0 / textureSize(sceneColor, 0)) * 3.5;
    vec3 bloom = vec3(0.0);
    const vec2 offsets[8] = vec2[](
        vec2(-1.0, -1.0), vec2(0.0, -1.4), vec2(1.0, -1.0),
        vec2(-1.4,  0.0),                  vec2(1.4,  0.0),
        vec2(-1.0,  1.0), vec2(0.0,  1.4), vec2(1.0,  1.0)
    );
    for (int i = 0; i < 8; ++i)
    {
        vec3 s = texture(sceneColor, clamp(uv + offsets[i] * texel, vec2(0.0), vec2(1.0))).rgb;
        bloom += max(s - vec3(bloomThreshold), vec3(0.0));
    }
    vec3 mid = texture(sceneColor, uv).rgb;
    bloom += max(mid - vec3(bloomThreshold), vec3(0.0));
    return bloom / 9.0;
}

void main()
{
    if (letterbox > 0.001 && (TexCoords.y < letterbox || TexCoords.y > 1.0 - letterbox))
    {
        FragColor = vec4(0.0, 0.0, 0.0, 1.0);
        return;
    }

    vec2 baseUV = TexCoords;
    vec2 texRes = vec2(textureSize(sceneColor, 0));
    if (pixelSize > 1.5)
    {
        vec2 grid = max(vec2(1.0), floor(texRes / pixelSize));
        baseUV = (floor(baseUV * grid) + 0.5) / grid;
    }

    vec2 renderUV = DistortUV(baseUV, fisheye);
    if (renderUV.x < 0.0 || renderUV.x > 1.0 || renderUV.y < 0.0 || renderUV.y > 1.0)
    {
        FragColor = vec4(0.0, 0.0, 0.0, 1.0);
        return;
    }

    vec3 hdr = SampleChromatic(renderUV);
    float ao=(ssaoEnabled || diagnostic==5)?CalcSSAO(renderUV):1.;
    if(diagnostic>0){
        FragColor=vec4(debugSurface(texture(sceneColor,renderUV).rgb,cameraZ(renderUV),ao),1.);
        return;
    }

    if (radialBlur > 0.001)
    {
        vec2 toCenter = vec2(0.5) - renderUV;
        vec3 acc = hdr;
        for (int i = 1; i <= 5; ++i)
        {
            vec2 sampleUv = clamp(renderUV + toCenter * (float(i) * 0.015 * radialBlur), vec2(0.0), vec2(1.0));
            acc += texture(sceneColor, sampleUv).rgb;
        }
        hdr = acc / 6.0;
    }

    if (sharpen > 0.001)
    {
        vec2 invRes = 1.0 / texRes;
        vec3 n = texture(sceneColor, clamp(renderUV + vec2(0.0, invRes.y), 0.0, 1.0)).rgb;
        vec3 s = texture(sceneColor, clamp(renderUV - vec2(0.0, invRes.y), 0.0, 1.0)).rgb;
        vec3 e = texture(sceneColor, clamp(renderUV + vec2(invRes.x, 0.0), 0.0, 1.0)).rgb;
        vec3 w = texture(sceneColor, clamp(renderUV - vec2(invRes.x, 0.0), 0.0, 1.0)).rgb;
        vec3 blur = (n + s + e + w) * 0.25;
        hdr = max(hdr + (hdr - blur) * sharpen, vec3(0.0));
    }


    hdr=focusBlur(sceneColor,renderUV,hdr,cameraZ(renderUV))*ao;
    if (volumetricEnabled)
    {
        hdr += SampleVolumetricSmooth(renderUV);
    }

    if (bloomIntensity > 0.001)
    {
        hdr += SampleBloom(renderUV) * (referenceView()?.084:bloomIntensity);
    }

    vec3 mapped = ACESFilm(hdr * (referenceView()?1.:exposure));
    mapped = pow(mapped, vec3(1.0 / 2.2));

    // Color grading
    mapped *= colorTint;
    mapped = clamp((mapped - 0.5) * contrast + 0.5, 0.0, 1.0);
    float lum = Luma(mapped);
    mapped = clamp(mix(vec3(lum), mapped, saturation), 0.0, 1.0);
    mapped=finishGrade(mapped);

    // Night Vision
    if (nightVision > 0.001)
    {
        float nvLum = clamp(pow(Luma(mapped) * 2.6 + 0.08, 0.85), 0.0, 1.0);
        float nvNoise = fract(sin(dot(TexCoords + vec2(uTime * 0.37, uTime * 0.71), vec2(12.9898, 78.233))) * 43758.5453) - 0.5;
        vec3 nvCol = vec3(0.14, 1.0, 0.32) * (nvLum + nvNoise * 0.12);
        mapped = mix(mapped, clamp(nvCol, 0.0, 1.0), clamp(nightVision, 0.0, 1.0));
    }

    if (vignetteStrength > 0.001)
    {
        float dist = length(TexCoords - vec2(0.5));
        float vig = smoothstep(0.90, 0.22, dist);
        mapped = mix(mapped * (1.0 - vignetteStrength), mapped, vig);
    }

    if (filmGrain > 0.001)
    {
        float noise = fract(sin(dot(TexCoords + vec2(uTime * 0.13, uTime * 0.27), vec2(12.9898, 78.233))) * 43758.5453) - 0.5;
        mapped += vec3(noise * filmGrain * 0.05);
        mapped = clamp(mapped, 0.0, 1.0);
    }

    if (scanlines > 0.001)
    {
        float sl = 0.5 + 0.5 * sin(gl_FragCoord.y * 1.5);
        mapped *= mix(1.0, 0.65 + 0.35 * sl, clamp(scanlines, 0.0, 1.0));
    }

    FragColor = vec4(mapped, 1.0);
}
