#pragma once
#include <array>
#include <chrono>
#include <cstdint>

namespace Flux {
struct FrameMetrics {
    enum Phase { Prepare, Depth, Geometry, Composite, Overlay, NumPhases };
    struct Counters {
        uint32_t draws=0;
        uint64_t triangles=0;
        float cpu=0,gpu=0;
    };
    struct Sample {
        std::array<Counters,NumPhases> pass{};
        Counters total{};
        float frame=0;
        uint64_t id=0;
        bool gpuValid=false;
    };
    void begin();
    void mark(Phase next);
    void end();
    void shutdown();
    const Sample& last() const {return complete;}
    void count(unsigned mode,int vertices);
    // Samples the resolved output on demand using a small fenced pixel buffer.
    bool sample(unsigned readFramebuffer,int width,int height);
    std::array<std::array<float,64>,3> rgb{};
    static FrameMetrics* active;
private:
    using Clock=std::chrono::steady_clock;
    static constexpr int latency=8;
    struct Slot {
        std::array<unsigned,NumPhases+1> query{};
        Sample frame;
        bool used=false;
    };
    std::array<Slot,latency> slots{};
    Clock::time_point previous{},start{};
    Phase phase=Prepare;
    uint64_t nextId=0;
    Sample current,complete;
    Slot* writing=nullptr;
    bool supported=false;
    unsigned previewTarget=0,previewColor=0,previewPBO=0;
    void* fence=nullptr;
    void poll();
};
void submitArrays(unsigned mode,int first,int count);
void submitElements(unsigned mode,int count,unsigned type,const void* indices);
} // namespace Flux
