#pragma once
#include <glm/glm.hpp>
#include <string>

namespace Flux {
struct RenderSettings {
    std::string environmentFile;
    bool editableEnvironment = false;
    bool bakedLighting = true;
    std::string assetRoot;
    bool planarReflections = true;
    bool bodyLens = true;
    bool flashlight = false;
    float shutterMs = 5.5f;
    glm::vec3 spaceBgColor = glm::vec3(0.015f, 0.018f, 0.028f);
    float starDensity = 1.0f;
    float nebulaIntensity = 0.85f;
    int skyMode = 0;
    std::string skyboxFolder = "textures/skybox";

    bool shadowsEnabled = true;
    float shadowOrthoSize = 24.0f;
    float lightNearPlane = 1.0f;
    float lightFarPlane = 60.0f;

    bool volumetricEnabled = true;
    int volumetricSteps = 48;
    float scatteringG = 0.62f;
    float fogDensity = 0.004f;
    float volumetricIntensity = 0.65f;
    float maxRayDistance = 75.0f;

    bool fogZoneEnabled = true;
    glm::vec3 fogZoneCenter = glm::vec3(0.0f, 0.0f, 0.0f);
    float fogZoneRadius = 14.0f;
    float fogZoneDensity = 0.045f;

    float exposure = 1.05f;
    float bloom = 1.f;
    float contrast = 1.f;
    float saturation = 1.f;
    glm::vec3 colorBalance{1.f};
    bool autoExposure = true;
    float adaptation = 1.f;
    float focusDistance = 5.f;
    float apertureBlur = 0.f;
    float reflectStrength = .42f;
    bool screenReflections = false;
    float sunPower = 1.f;
    glm::vec3 sunTint{1.f};
    // Viewport diagnostics are transient and never serialized.
    int diagnostic = 0;
    bool compareGrade = false;
    float comparisonSplit = .5f;
    float vignetteStrength = 0.25f;
    float fisheye = 0.0f;
    float chromaticAberration = 0.0f;
    float filmGrain = 0.0f;
    float starBrightness = 1.8f;
    bool fxaaEnabled = true;
    bool showEditorGrid = true;

    bool ssaoEnabled = false;
    float ssaoRadius = 0.55f;
    float ssaoIntensity = 0.75f;
};

} // namespace Flux
