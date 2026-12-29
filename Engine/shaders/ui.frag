#version 330 core
out vec4 FragColor;

in vec2 TexCoords;

uniform int uMode; // 0 = SDF Panel/Image/Bar, 1 = Font Glyph
uniform sampler2D uTex;
uniform int uUseTex;

uniform vec4 uColor;
uniform vec4 uBorderColor;
uniform vec2 uSize;
uniform float uRadius;
uniform float uBorderWidth;

float roundedBoxSDF(vec2 p, vec2 b, float r)
{
    vec2 q = abs(p) - b + r;
    return length(max(q, 0.0)) + min(max(q.x, q.y), 0.0) - r;
}

void main()
{
    if (uMode == 1)
    {
        float alpha = texture(uTex, TexCoords).r;
        if (alpha <= 0.01) discard;
        FragColor = vec4(uColor.rgb, uColor.a * alpha);
        return;
    }

    vec2 p = (TexCoords - vec2(0.5)) * uSize;
    vec2 halfSize = uSize * 0.5;
    float r = clamp(uRadius, 0.0, min(halfSize.x, halfSize.y));
    float d = roundedBoxSDF(p, halfSize, r);

    float outerAlpha = 1.0 - smoothstep(-0.75, 0.75, d);
    if (outerAlpha <= 0.002) discard;

    vec4 col = uColor;
    if (uUseTex != 0)
    {
        // RenderSystem textures are flipped vertically on load (bottom-up OpenGL convention)
        vec4 texCol = texture(uTex, vec2(TexCoords.x, 1.0 - TexCoords.y));
        col *= texCol;
    }

    if (uBorderWidth > 0.01)
    {
        float borderMix = smoothstep(-uBorderWidth - 0.75, -uBorderWidth + 0.75, d);
        col = mix(col, uBorderColor, borderMix);
    }

    FragColor = vec4(col.rgb, col.a * outerAlpha);
}
