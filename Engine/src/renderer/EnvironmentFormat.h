#pragma once

// On-disk layout shared by Flux3D and the optional offline light baker.
// All distances in metres, all radiometric data scene-linear, Y points up.
#include <cstdint>
#include <glm/glm.hpp>

namespace Flux::Environment {
using U32 = std::uint32_t;
using glm::vec2;
using glm::vec3;

enum Surface : U32 {
    Prop = 0,
    Stone = 1,
    Paint = 2,
    Column = 3,
    Pavement = 4,
    Steel = 5,
    Stencil = 6,
    Foliage = 7,
    Emitter = 8,
    Glass = 9,
    Brick = 10,
    Wood = 11,
    Stripes = 12,
    Rubber = 13,
    Yard = 14
};

struct Header {
    char magic[4];
    U32 vertices, indices, groups, materials, lights, atlasWidth, atlasHeight;
    vec3 sunDirection, sunlight, sky;
};

struct Material {
    char maps[64];
    U32 surface;
    float roughness, metallic, relief;
    vec3 diffuse;
    float emission;
};

struct Group {
    U32 first, count, material;
    vec3 lower, upper;
};

struct Light {
    vec3 position;
    float radius;
    vec3 color;
    float range;
};

struct Vertex {
    vec3 position;
    U32 normal; // 10:10:10:2 signed normalized
    vec2 uv;
    U32 tint;                    // sqrt(linear / 4), RGBA8
    U32 chart;                   // two UNORM16s, zero for vertex lighting
    std::uint16_t irradiance[4]; // RGB16F + visibility
    U32 direction;               // incident light moment, UNORM8
};

static_assert(sizeof(Header) == 68 && sizeof(Material) == 96 && sizeof(Group) == 36 && sizeof(Light) == 32 &&
                  sizeof(Vertex) == 44,
              "Use tightly packed GLM types");
} // namespace Flux::Environment
