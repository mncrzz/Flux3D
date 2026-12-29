#version 330 core
out vec4 FragColor;

in vec3 LocalDir;

uniform float uTime;
uniform float starDensity;
uniform float nebulaIntensity;
uniform vec3 spaceBgColor;
uniform int skyMode; // 0 = Procedural Space, 1 = Custom Cubemap
uniform samplerCube customSkybox;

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

    float nx00 = mix(n000, n100, f.x);
    float nx10 = mix(n010, n110, f.x);
    float nx01 = mix(n001, n101, f.x);
    float nx11 = mix(n011, n111, f.x);

    float nxy0 = mix(nx00, nx10, f.y);
    float nxy1 = mix(nx01, nx11, f.y);

    return mix(nxy0, nxy1, f.z);
}

float fbm(vec3 p)
{
    float v = 0.0;
    float a = 0.5;
    for (int i = 0; i < 4; ++i)
    {
        v += a * noise3(p);
        p *= 2.03;
        a *= 0.5;
    }
    return v;
}

float starLayer(vec3 dir, float scale, float threshold)
{
    vec3 cell = floor(dir * scale);
    vec3 f = fract(dir * scale) - 0.5;
    float rnd = hash31(cell);
    if (rnd < threshold) return 0.0;

    vec3 offset = vec3(
        hash31(cell + 1.3) - 0.5,
        hash31(cell + 7.1) - 0.5,
        hash31(cell + 13.7) - 0.5
    ) * 0.55;

    float d = length(f - offset);
    float twinkle = 0.85 + 0.15 * sin(uTime * (1.0 + rnd * 3.0) + rnd * 40.0);
    return smoothstep(0.18, 0.0, d) * twinkle * (0.4 + 0.6 * rnd);
}

void main()
{
    vec3 dir = normalize(LocalDir);
    if(skyMode==2){
        float horizon=smoothstep(-.42,.62,dir.y);
        vec3 sky=mix(vec3(.2,.196,.183),vec3(.081,.109,.149),horizon);
        sky+=.11*pow(max(0.,dot(dir,normalize(vec3(-.73,.46,-.3)))),3.);
        FragColor=vec4(sky,1.);
        return;
    }

    if (skyMode == 1)
    {
        FragColor = vec4(texture(customSkybox, dir).rgb, 1.0);
        return;
    }

    float band = exp(-pow(dir.y * 2.4 + dir.x * 0.6, 2.0));
    vec3 baseSky = max(spaceBgColor, vec3(0.06, 0.08, 0.12));
    vec3 col = baseSky * (0.8 + 0.5 * band);

    float dust = fbm(dir * 2.5 + vec3(0.0, 0.0, uTime * 0.002));
    float dust2 = fbm(dir * 5.2 - 3.1);
    vec3 dustCol = mix(vec3(0.05, 0.08, 0.14), vec3(0.12, 0.08, 0.09), dust2);
    col += dustCol * pow(dust, 1.8) * band * nebulaIntensity;

    float s1 = starLayer(dir, 140.0, 1.0 - 0.035 * max(starDensity, 1.0));
    float s2 = starLayer(dir, 65.0, 1.0 - 0.015 * max(starDensity, 1.0));

    float temp = hash31(floor(dir * 65.0));
    vec3 starTint = mix(vec3(0.75, 0.84, 1.0), vec3(1.0, 0.92, 0.82), temp);

    col += starTint * (s1 * 1.5 + s2 * 2.5);

    FragColor = vec4(col, 1.0);
}
