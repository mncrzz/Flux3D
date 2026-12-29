#pragma once
#include "renderer/Shader.h"
#include "renderer/RenderSettings.h"

namespace Flux {
inline void bindCameraEffects(const Shader& shader,const RenderSettings& s){
    shader.setVec4("grade",glm::vec4(s.contrast,s.saturation,s.bloom,s.comparisonSplit));
    shader.setVec3("balance",s.colorBalance);
    shader.setVec2("focusLens",glm::vec2(s.focusDistance,s.apertureBlur));
    shader.setInt("diagnostic",s.diagnostic);
    shader.setBool("compareGrade",s.compareGrade);
}
} // namespace Flux
