#pragma once

#include <glm/glm.hpp>
#include <string>
#include <memory>

struct ma_engine;

namespace Flux {

class AudioEngine {
public:
    AudioEngine();
    ~AudioEngine();

    bool initialize();
    void shutdown();

    void updateListener(const glm::vec3& position, const glm::vec3& forward, const glm::vec3& up);

    void playSound2D(const std::string& path, float volume = 1.0f, float pitch = 1.0f, bool loop = false);
    void playSound3D(const std::string& path, const glm::vec3& position, float volume = 1.0f, float pitch = 1.0f,
                     bool loop = false, float minDistance = 1.0f, float maxDistance = 35.0f);
    void playImpactSound(const glm::vec3& position, float impulse, float maxDistance = 35.0f);
    void stopAll();

    bool isInitialized() const { return initialized; }

private:
    std::unique_ptr<ma_engine> engine;
    bool initialized = false;
};

} // namespace Flux
