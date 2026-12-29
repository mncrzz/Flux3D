#pragma once
#include "renderer/FrameMetrics.h"
#include <array>
#include <glm/glm.hpp>
#include <string>

namespace Flux {
struct RenderSettings;
namespace Studio {
class GlassLayer;

struct Telemetry {
    bool stats=true,modes=true,coordinates=true,duringPlay=false;

    bool blocks() const;
    void reset();
    void load(const std::string& value);
    std::string save() const;
    void draw(GlassLayer&,const FrameMetrics::Sample&,const RenderSettings&,
              bool environment,glm::vec2 origin,glm::ivec2 size,glm::vec3 camera,
              const glm::vec3* selected,bool playing,const std::string& keys);

private:
    struct Card {
        // Negative coordinates mean auto placement. Dragged positions are fractions
        // of the available travel so panels stay inside a resized viewport.
        glm::vec2 position{-1.f},min{},max{};
        float alpha=0,hover=0;
        bool hit=false;
    };
    std::array<Card,3> cards{};
    int moving=-1;
    glm::vec2 grab{};
    uint64_t measured=0;
    float frameMs=0,ramMiB=0,ramTarget=0,scaleMax=16;
    double nextRamQuery=0;
    std::array<float,72> samples{};
    unsigned head=0,count=0;
    std::array<float,16> modeFade{};
    float modeHeight=0;
    void measure(const FrameMetrics::Sample&);
};
} // namespace Studio
} // namespace Flux
