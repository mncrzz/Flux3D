#version 330 core
out vec4 FragColor;

in vec3 FragPos;
in vec3 Normal;

uniform vec3 viewPos;
uniform vec3 lightColor;
uniform float starBrightness;

void main()
{
    vec3 N = normalize(Normal);
    vec3 V = normalize(viewPos - FragPos);
    float limb = pow(max(dot(N, V), 0.0), 0.6);
    vec3 col = lightColor * starBrightness * (0.45 + 0.55 * limb);
    FragColor = vec4(col, 1.0);
}
