#pragma once

#include "scene/World.h"
#include "renderer/Shader.h"
#include <glm/glm.hpp>
#include <memory>
#include <string>
#include <vector>

namespace Flux {

class RenderSystem;

struct RuntimeUIElement {
    int id = 0;
    std::string name;
    UIElementComponent comp;
};

struct UIRect {
    float x = 0.0f;
    float y = 0.0f;
    float w = 0.0f;
    float h = 0.0f;
};

class GameUISystem {
public:
    GameUISystem() = default;
    ~GameUISystem();

    bool initialize();
    void shutdown();

    void clearRuntime();
    int createRuntimeElement(const std::string& name, const UIElementComponent& comp);
    RuntimeUIElement* findRuntimeById(int id);
    RuntimeUIElement* findRuntimeByName(const std::string& name);
    bool removeRuntimeById(int id);

    // Works seamlessly for both runtime IDs (>= 100000) and SceneObject IDs (< 100000)
    UIElementComponent* resolveElement(World* world, int id);
    int findAnyByName(World* world, const std::string& name);

    // Mouse input & button click detection (returns true if UI consumed the hover/click)
    bool updateInput(World& world, int vw, int vh, float mouseX, float mouseY,
                     bool mouseDown, bool mouseClicked, bool allowInteraction);
    std::vector<int> consumeClickedIds();

    void render(const World& world, RenderSystem& renderer, int vw, int vh);

    int getViewportWidth() const { return lastVW; }
    int getViewportHeight() const { return lastVH; }

    static UIRect computeRect(const UIElementComponent& c, int vw, int vh);

private:
    std::unique_ptr<Shader> uiShader;
    unsigned int quadVAO = 0;
    unsigned int quadVBO = 0;
    unsigned int fontTex = 0;
    bool fontLoaded = false;

    float bakedFontSize = 42.0f;
    float fontAscent = 34.0f;
    float fontDescent = -8.0f;
    float fontLineGap = 4.0f;

    struct GlyphData {
        unsigned short x0 = 0, y0 = 0, x1 = 0, y1 = 0;
        float xoff = 0, yoff = 0, xadvance = 0;
        float xoff2 = 0, yoff2 = 0;
    };
    std::vector<GlyphData> asciiGlyphs; // 0x0020 .. 0x007E (95)
    std::vector<GlyphData> cyrGlyphs;   // 0x0400 .. 0x045F (96)

    std::vector<RuntimeUIElement> runtimeElements;
    std::vector<int> clickedIds;
    int nextRuntimeId = 100001;
    int lastVW = 1280;
    int lastVH = 720;

    bool loadFontAtlas(const std::string& ttfPath);
    const GlyphData* getGlyph(uint32_t cp) const;
    float measureLineWidth(const std::string& line, float scale) const;
    void drawRect(const glm::mat4& proj, float x, float y, float w, float h,
                  const glm::vec4& color, const glm::vec4& borderCol, float borderW,
                  float radius, unsigned int texId = 0);
    void drawTextBlock(const glm::mat4& proj, const UIElementComponent& c, const UIRect& rect);
    void renderSingleElement(const glm::mat4& proj, RenderSystem& renderer, const UIElementComponent& c,
                             int vw, int vh);
};

} // namespace Flux
