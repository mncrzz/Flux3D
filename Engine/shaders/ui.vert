#version 330 core
layout (location = 0) in vec2 aPos;
layout (location = 1) in vec2 aTexCoords;

uniform mat4 uProjection;
uniform vec2 uPos;
uniform vec2 uSize;
uniform vec4 uUVRect;

out vec2 TexCoords;

void main()
{
    // Quad VAO in RenderSystem uses [-1..1] coords with [0..1] bottom-left UVs.
    // Remap aPos [-1..1] to [0..1] top-down UI pixel space.
    vec2 norm = vec2(aPos.x * 0.5 + 0.5, 0.5 - aPos.y * 0.5);
    vec2 px = uPos + norm * uSize;
    gl_Position = uProjection * vec4(px, 0.0, 1.0);
    TexCoords = mix(uUVRect.xy, uUVRect.zw, norm);
}
