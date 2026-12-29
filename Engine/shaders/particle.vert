#version 330 core
layout (location = 0) in vec2 aPos;
layout (location = 1) in vec2 aTexCoords;

uniform mat4 projection;
uniform mat4 view;
uniform vec3 uCenter;
uniform float uSize;
uniform vec4 uColor;

out vec2 TexCoords;
out vec4 ParticleColor;

void main()
{
    TexCoords = aTexCoords;
    ParticleColor = uColor;

    // 2D Camera-facing billboard quad
    vec3 camRight = vec3(view[0][0], view[1][0], view[2][0]);
    vec3 camUp    = vec3(view[0][1], view[1][1], view[2][1]);

    vec3 worldPos = uCenter + (camRight * aPos.x + camUp * aPos.y) * uSize;
    gl_Position = projection * view * vec4(worldPos, 1.0);
}
