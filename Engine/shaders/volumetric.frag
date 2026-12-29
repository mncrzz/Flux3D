#version 330 core
out vec4 FragColor;
in vec2 TexCoords;

uniform sampler2D depthTexture;
uniform sampler2D shadowMap;

uniform mat4 invViewProj;
uniform mat4 lightSpaceMatrix;
uniform vec3 cameraPos;
uniform vec3 lightPos;
uniform vec3 lightColor;

uniform int numSteps;
uniform float scatteringG;
uniform float fogDensity;
uniform float volumetricIntensity;
uniform float maxRayDistance;
uniform bool shadowsEnabled;
uniform float uTime;

// Localized Fog / Dust Zone
uniform bool fogZoneEnabled;
uniform vec3 fogZoneCenter;
uniform float fogZoneRadius;
uniform float fogZoneDensity;

float InterleavedGradientNoise(vec2 screenPos)
{
    vec3 magic = vec3(0.06711056, 0.00583715, 52.9829189);
    return fract(magic.z * fract(dot(screenPos, magic.xy)));
}

float hash31(vec3 p)
{
    p = fract(p * vec3(443.897, 441.423, 437.195));
    p += dot(p, p.yzx + 19.19);
    return fract((p.x + p.y) * p.z);
}

float noise3(vec3 p)
{
    vec3 i = floor(p);
    vec3 f = fract(p);
    f = f * f * (3.0 - 2.0 * f);
    float n000 = hash31(i + vec3(0,0,0));
    float n100 = hash31(i + vec3(1,0,0));
    float n010 = hash31(i + vec3(0,1,0));
    float n110 = hash31(i + vec3(1,1,0));
    float n001 = hash31(i + vec3(0,0,1));
    float n101 = hash31(i + vec3(1,0,1));
    float n011 = hash31(i + vec3(0,1,1));
    float n111 = hash31(i + vec3(1,1,1));
    return mix(
        mix(mix(n000, n100, f.x), mix(n010, n110, f.x), f.y),
        mix(mix(n001, n101, f.x), mix(n011, n111, f.x), f.y),
        f.z
    );
}

float HenyeyGreenstein(float cosTheta, float g)
{
    float g2 = g * g;
    float denom = max(1.0 + g2 - 2.0 * g * cosTheta, 0.0001);
    return (1.0 - g2) / (4.0 * 3.14159265 * pow(denom, 1.5));
}

float SampleShadow(vec3 worldPos)
{
    if (!shadowsEnabled) return 1.0;

    vec4 lightClip = lightSpaceMatrix * vec4(worldPos, 1.0);
    vec3 proj = lightClip.xyz / lightClip.w;
    proj = proj * 0.5 + 0.5;

    if (proj.z > 1.0 || proj.x < 0.0 || proj.x > 1.0 || proj.y < 0.0 || proj.y > 1.0)
        return 1.0;

    float closest = texture(shadowMap, proj.xy).r;
    return (proj.z - 0.004 <= closest) ? 1.0 : 0.0;
}

float LocalDensity(vec3 pos)
{
    float d = fogDensity;
    if (fogZoneEnabled)
    {
        float distZone = length(pos - fogZoneCenter);
        if (distZone < fogZoneRadius)
        {
            float falloff = 1.0 - smoothstep(fogZoneRadius * 0.25, fogZoneRadius, distZone);
            float wisp = 0.65 + 0.55 * noise3(pos * 0.25 + vec3(uTime * 0.05, 0.0, uTime * 0.03));
            d += fogZoneDensity * falloff * wisp;
        }
    }
    return d;
}

void main()
{
    float depth = texture(depthTexture, TexCoords).r;

    vec4 ndc = vec4(TexCoords * 2.0 - 1.0, depth * 2.0 - 1.0, 1.0);
    vec4 worldH = invViewProj * ndc;
    vec3 worldPos = worldH.xyz / worldH.w;

    vec3 rayVec = worldPos - cameraPos;
    float rayLen = length(rayVec);
    vec3 rayDir = rayVec / max(rayLen, 0.0001);

    float marchDist = min(rayLen, maxRayDistance);
    int steps = clamp(numSteps, 8, 96);
    float stepSize = marchDist / float(steps);

    float jitter = InterleavedGradientNoise(gl_FragCoord.xy);
    vec3 currentPos = cameraPos + rayDir * (stepSize * jitter);

    vec3 accum = vec3(0.0);
    float transmittance = 1.0;

    for (int i = 0; i < 96; ++i)
    {
        if (i >= steps) break;

        float localD = LocalDensity(currentPos);
        if (localD > 0.0001)
        {
            vec3 toLight = lightPos - currentPos;
            float distToLight = length(toLight);
            vec3 lightDir = toLight / max(distToLight, 0.0001);

            float vis = SampleShadow(currentPos);
            if (vis > 0.0)
            {
                float cosTheta = dot(rayDir, lightDir);
                float phase = HenyeyGreenstein(cosTheta, clamp(scatteringG, -0.9, 0.9));
                float atten = 1.0 / (1.0 + 0.02 * distToLight + 0.004 * distToLight * distToLight);
                accum += lightColor * (vis * (0.04 + phase) * atten * localD * stepSize) * transmittance;
            }
            transmittance *= exp(-localD * stepSize * 0.35);
        }

        currentPos += rayDir * stepSize;
    }

    FragColor = vec4(accum * volumetricIntensity, 1.0);
}
