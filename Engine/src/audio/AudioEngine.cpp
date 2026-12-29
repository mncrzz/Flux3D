#define MINIAUDIO_IMPLEMENTATION
#include "libs/miniaudio.h"
#include "audio/AudioEngine.h"
#include <iostream>
#include <vector>
#include <filesystem>
#include <fstream>
#include <cmath>
#include <algorithm>

namespace Flux {

struct ActiveSound {
    ma_sound sound;
    bool active = false;
};

static std::vector<ActiveSound*> g_activeSounds;
static int g_impactsThisTick = 0;

AudioEngine::AudioEngine() = default;

AudioEngine::~AudioEngine() {
    shutdown();
}

bool AudioEngine::initialize() {
    if (initialized) return true;

    engine = std::make_unique<ma_engine>();
    ma_engine_config config = ma_engine_config_init();
    config.channels=2;
    config.sampleRate=48000;
    config.periodSizeInMilliseconds=10;
    ma_result res = ma_engine_init(&config, engine.get());
    if (res != MA_SUCCESS) {
        std::cerr << "[AudioEngine] Failed to initialize miniaudio, error code: " << res << std::endl;
        engine.reset();
        return false;
    }

    initialized = true;
    std::cout << "[AudioEngine] 3D Spatial Audio Engine initialized successfully." << std::endl;
    return true;
}

void AudioEngine::shutdown() {
    stopAll();
    if (initialized && engine) {
        ma_engine_uninit(engine.get());
        engine.reset();
        initialized = false;
    }
}

void AudioEngine::updateListener(const glm::vec3& position, const glm::vec3& forward, const glm::vec3& up) {
    if (!initialized || !engine) return;

    g_impactsThisTick = 0;
    ma_engine_listener_set_position(engine.get(), 0, position.x, position.y, position.z);
    ma_engine_listener_set_direction(engine.get(), 0, forward.x, forward.y, forward.z);
    ma_engine_listener_set_world_up(engine.get(), 0, up.x, up.y, up.z);

    // Clean up finished sounds
    for (auto it = g_activeSounds.begin(); it != g_activeSounds.end();) {
        ActiveSound* as = *it;
        if (!ma_sound_is_playing(&as->sound) && !ma_sound_is_looping(&as->sound)) {
            ma_sound_uninit(&as->sound);
            delete as;
            it = g_activeSounds.erase(it);
        } else {
            ++it;
        }
    }
}

void AudioEngine::playSound2D(const std::string& path, float volume, float pitch, bool loop) {
    if (!initialized || !engine || path.empty()) return;
    const auto file=std::filesystem::u8path(path);
    std::error_code ec;
    if (!std::filesystem::is_regular_file(file,ec)) {
        std::cerr << "[AudioEngine] File not found: " << path << std::endl;
        return;
    }

    auto* as = new ActiveSound();
    ma_result res = ma_sound_init_from_file_w(engine.get(), file.c_str(), MA_SOUND_FLAG_ASYNC, nullptr, nullptr, &as->sound);
    if (res != MA_SUCCESS) {
        delete as;
        return;
    }

    ma_sound_set_spatialization_enabled(&as->sound, MA_FALSE);
    ma_sound_set_volume(&as->sound, volume);
    ma_sound_set_pitch(&as->sound, pitch);
    ma_sound_set_looping(&as->sound, loop ? MA_TRUE : MA_FALSE);
    ma_sound_start(&as->sound);
    g_activeSounds.push_back(as);
}

void AudioEngine::playSound3D(const std::string& path, const glm::vec3& position, float volume, float pitch,
                             bool loop, float minDistance, float maxDistance) {
    if (!initialized || !engine || path.empty()) return;
    const auto file=std::filesystem::u8path(path);
    std::error_code ec;
    if (!std::filesystem::is_regular_file(file,ec)) {
        std::cerr << "[AudioEngine] File not found: " << path << std::endl;
        return;
    }

    auto* as = new ActiveSound();
    ma_result res = ma_sound_init_from_file_w(engine.get(), file.c_str(), MA_SOUND_FLAG_ASYNC, nullptr, nullptr, &as->sound);
    if (res != MA_SUCCESS) {
        delete as;
        return;
    }

    ma_sound_set_spatialization_enabled(&as->sound, MA_TRUE);
    ma_sound_set_position(&as->sound, position.x, position.y, position.z);
    ma_sound_set_volume(&as->sound, volume);
    ma_sound_set_pitch(&as->sound, pitch);
    ma_sound_set_looping(&as->sound, loop ? MA_TRUE : MA_FALSE);
    ma_sound_set_min_distance(&as->sound, minDistance);
    ma_sound_set_max_distance(&as->sound, maxDistance);
    ma_sound_start(&as->sound);
    g_activeSounds.push_back(as);
}

static void ensureDefaultImpactSound() {
    std::string path = "audio/impact.wav";
    if (std::filesystem::exists(path)) return;
    std::error_code ec;
    std::filesystem::create_directories("audio", ec);

    // Synthesize a clean, natural physics impact thud (0.14s, 44100Hz, 16-bit mono sine drop, NO noise)
    const int sampleRate = 44100;
    const int numSamples = static_cast<int>(sampleRate * 0.14f);
    std::vector<int16_t> pcm(numSamples);

    double phase = 0.0;
    const double twoPi = 6.283185307179586;
    for (int i = 0; i < numSamples; ++i) {
        float t = static_cast<float>(i) / sampleRate;
        float freq = 90.0f * std::exp(-t * 30.0f) + 38.0f;
        phase += twoPi * freq / sampleRate;
        float decay = std::exp(-t * 26.0f);
        float val = static_cast<float>(std::sin(phase)) * decay;
        val = std::clamp(val * 1.25f, -1.0f, 1.0f);
        pcm[i] = static_cast<int16_t>(val * 32000.0f);
    }

    std::ofstream out(path, std::ios::binary);
    if (!out.is_open()) return;

    int32_t dataSize = numSamples * sizeof(int16_t);
    int32_t chunkSize = 36 + dataSize;
    int16_t audioFormat = 1; // PCM
    int16_t numChannels = 1;
    int32_t byteRate = sampleRate * numChannels * sizeof(int16_t);
    int16_t blockAlign = numChannels * sizeof(int16_t);
    int16_t bitsPerSample = 16;

    out.write("RIFF", 4);
    out.write(reinterpret_cast<const char*>(&chunkSize), 4);
    out.write("WAVE", 4);
    out.write("fmt ", 4);
    int32_t subchunk1Size = 16;
    out.write(reinterpret_cast<const char*>(&subchunk1Size), 4);
    out.write(reinterpret_cast<const char*>(&audioFormat), 2);
    out.write(reinterpret_cast<const char*>(&numChannels), 2);
    out.write(reinterpret_cast<const char*>(&sampleRate), 4);
    out.write(reinterpret_cast<const char*>(&byteRate), 4);
    out.write(reinterpret_cast<const char*>(&blockAlign), 2);
    out.write(reinterpret_cast<const char*>(&bitsPerSample), 2);
    out.write("data", 4);
    out.write(reinterpret_cast<const char*>(&dataSize), 4);
    out.write(reinterpret_cast<const char*>(pcm.data()), dataSize);
}

void AudioEngine::playImpactSound(const glm::vec3& position, float impulse, float maxDistance) {
    if (!initialized || !engine) return;
    if (g_impactsThisTick >= 2) return;
    ++g_impactsThisTick;

    std::string soundPath = "sounds/hit.wav";
    if (!std::filesystem::exists(soundPath)) {
        ensureDefaultImpactSound();
        soundPath = "audio/impact.wav";
    }

    float vol = std::clamp(impulse * 0.015f, 0.10f, 0.40f);
    float pitch = 0.92f + ((rand() % 16) / 100.0f);
    playSound3D(soundPath, position, vol, pitch, false, 2.0f, maxDistance);
}

void AudioEngine::stopAll() {
    for (ActiveSound* as : g_activeSounds) {
        ma_sound_stop(&as->sound);
        ma_sound_uninit(&as->sound);
        delete as;
    }
    g_activeSounds.clear();
}

} // namespace Flux
