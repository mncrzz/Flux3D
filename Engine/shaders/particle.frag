#version 330 core
out vec4 FragColor;

in vec2 TexCoords;
in vec4 ParticleColor;

uniform sampler2D uParticleTex;
uniform int uUseTexture;

void main()
{
    vec4 texColor = vec4(1.0);
    if (uUseTexture != 0) {
        texColor = texture(uParticleTex, TexCoords);
        if (texColor.a < 0.05) discard;
        FragColor = texColor * ParticleColor;
    } else {
        // Soft radial particle shape for glowing fire/sparks
        float dist = length(TexCoords - vec2(0.5));
        if (dist > 0.5) discard;
        float alpha = smoothstep(0.5, 0.0, dist) * ParticleColor.a;
        FragColor = vec4(ParticleColor.rgb * 1.5, alpha);
    }
}
