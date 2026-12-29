#include "ui/GameUISystem.h"
#include "renderer/RenderSystem.h"
#include <glad/glad.h>
#include <glm/gtc/matrix_transform.hpp>
#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <sstream>

#define STBTT_STATIC
#define STB_TRUETYPE_IMPLEMENTATION
// Standalone stb font rasterizer, compiled into the runtime with internal linkage.
#include "libs/imgui-docking/imstb_truetype.h"

namespace fs = std::filesystem;

namespace Flux {

namespace {

uint32_t decodeUtf8(const std::string& s, size_t& i) {
    if (i >= s.size()) return 0;
    unsigned char c = static_cast<unsigned char>(s[i]);
    if (c < 0x80) {
        i += 1;
        return c;
    } else if ((c & 0xE0) == 0xC0 && i + 1 < s.size()) {
        uint32_t cp = ((c & 0x1F) << 6) | (static_cast<unsigned char>(s[i + 1]) & 0x3F);
        i += 2;
        return cp;
    } else if ((c & 0xF0) == 0xE0 && i + 2 < s.size()) {
        uint32_t cp = ((c & 0x0F) << 12) |
                      ((static_cast<unsigned char>(s[i + 1]) & 0x3F) << 6) |
                      (static_cast<unsigned char>(s[i + 2]) & 0x3F);
        i += 3;
        return cp;
    } else if ((c & 0xF8) == 0xF0 && i + 3 < s.size()) {
        i += 4;
        return '?';
    }
    i += 1;
    return '?';
}

} // namespace

GameUISystem::~GameUISystem() {
    shutdown();
}

bool GameUISystem::initialize() {
    uiShader = std::make_unique<Shader>();
    std::string err;
    if (!uiShader->loadFromFiles("ui", "shaders/ui.vert", "shaders/ui.frag", &err)) {
        std::cerr << "[GameUI] Shader load failed: " << err << std::endl;
        return false;
    }

    float quadVerts[] = {
        -1.0f,  1.0f,  0.0f, 1.0f,
        -1.0f, -1.0f,  0.0f, 0.0f,
         1.0f, -1.0f,  1.0f, 0.0f,
        -1.0f,  1.0f,  0.0f, 1.0f,
         1.0f, -1.0f,  1.0f, 0.0f,
         1.0f,  1.0f,  1.0f, 1.0f
    };
    glGenVertexArrays(1, &quadVAO);
    glGenBuffers(1, &quadVBO);
    glBindVertexArray(quadVAO);
    glBindBuffer(GL_ARRAY_BUFFER, quadVBO);
    glBufferData(GL_ARRAY_BUFFER, sizeof(quadVerts), quadVerts, GL_STATIC_DRAW);
    glEnableVertexAttribArray(0);
    glVertexAttribPointer(0, 2, GL_FLOAT, GL_FALSE, 4 * sizeof(float), (void*)0);
    glEnableVertexAttribArray(1);
    glVertexAttribPointer(1, 2, GL_FLOAT, GL_FALSE, 4 * sizeof(float), (void*)(2 * sizeof(float)));
    glBindVertexArray(0);

    const char* fontCandidates[] = {
        "Assets/Fonts/ui.ttf",
        "C:\\Windows\\Fonts\\segoeui.ttf",
        "C:\\Windows\\Fonts\\arial.ttf",
        "C:\\Windows\\Fonts\\tahoma.ttf",
        "C:\\Windows\\Fonts\\consola.ttf"
    };
    for (const char* path : fontCandidates) {
        if (fs::exists(fs::u8path(path)) && loadFontAtlas(path)) {
            fontLoaded = true;
            break;
        }
    }
    if (!fontLoaded) {
        std::cerr << "[GameUI] Warning: Failed to load any TrueType font for in-game UI." << std::endl;
    }
    return true;
}

void GameUISystem::shutdown() {
    if (fontTex) { glDeleteTextures(1, &fontTex); fontTex = 0; }
    if (quadVAO) { glDeleteVertexArrays(1, &quadVAO); quadVAO = 0; }
    if (quadVBO) { glDeleteBuffers(1, &quadVBO); quadVBO = 0; }
    uiShader.reset();
    runtimeElements.clear();
    fontLoaded = false;
}

bool GameUISystem::loadFontAtlas(const std::string& ttfPath) {
    std::ifstream in(fs::u8path(ttfPath), std::ios::binary | std::ios::ate);
    if (!in.is_open()) return false;
    std::streamsize sz = in.tellg();
    if (sz <= 0) return false;
    in.seekg(0, std::ios::beg);
    std::vector<unsigned char> ttfBuf(static_cast<size_t>(sz));
    if (!in.read(reinterpret_cast<char*>(ttfBuf.data()), sz)) return false;

    stbtt_fontinfo info;
    if (!stbtt_InitFont(&info, ttfBuf.data(), 0)) return false;

    float scale = stbtt_ScaleForPixelHeight(&info, bakedFontSize);
    int asc = 0, desc = 0, lg = 0;
    stbtt_GetFontVMetrics(&info, &asc, &desc, &lg);
    fontAscent = asc * scale;
    fontDescent = desc * scale;
    fontLineGap = lg * scale;

    const int atlasW = 1024;
    const int atlasH = 1024;
    std::vector<unsigned char> bitmap(atlasW * atlasH, 0);

    asciiGlyphs.assign(95, GlyphData{});
    cyrGlyphs.assign(96, GlyphData{});
    std::vector<stbtt_packedchar> pcAscii(95);
    std::vector<stbtt_packedchar> pcCyr(96);

    stbtt_pack_context pc;
    if (!stbtt_PackBegin(&pc, bitmap.data(), atlasW, atlasH, 0, 1, nullptr)) return false;
    stbtt_PackSetOversampling(&pc, 2, 2);

    stbtt_pack_range ranges[2] = {};
    ranges[0].font_size = bakedFontSize;
    ranges[0].first_unicode_codepoint_in_range = 0x0020;
    ranges[0].num_chars = 95;
    ranges[0].chardata_for_range = pcAscii.data();

    ranges[1].font_size = bakedFontSize;
    ranges[1].first_unicode_codepoint_in_range = 0x0400;
    ranges[1].num_chars = 96;
    ranges[1].chardata_for_range = pcCyr.data();

    stbtt_PackFontRanges(&pc, ttfBuf.data(), 0, ranges, 2);
    stbtt_PackEnd(&pc);

    for (size_t i = 0; i < pcAscii.size(); ++i) {
        asciiGlyphs[i] = { pcAscii[i].x0, pcAscii[i].y0, pcAscii[i].x1, pcAscii[i].y1,
                           pcAscii[i].xoff, pcAscii[i].yoff, pcAscii[i].xadvance,
                           pcAscii[i].xoff2, pcAscii[i].yoff2 };
    }
    for (size_t i = 0; i < pcCyr.size(); ++i) {
        cyrGlyphs[i] = { pcCyr[i].x0, pcCyr[i].y0, pcCyr[i].x1, pcCyr[i].y1,
                         pcCyr[i].xoff, pcCyr[i].yoff, pcCyr[i].xadvance,
                         pcCyr[i].xoff2, pcCyr[i].yoff2 };
    }

    if (fontTex) glDeleteTextures(1, &fontTex);
    glGenTextures(1, &fontTex);
    glBindTexture(GL_TEXTURE_2D, fontTex);
    glPixelStorei(GL_UNPACK_ALIGNMENT, 1);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_R8, atlasW, atlasH, 0, GL_RED, GL_UNSIGNED_BYTE, bitmap.data());
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
    glPixelStorei(GL_UNPACK_ALIGNMENT, 4);
    return true;
}

const GameUISystem::GlyphData* GameUISystem::getGlyph(uint32_t cp) const {
    if (cp >= 0x0020 && cp <= 0x007E) {
        return &asciiGlyphs[cp - 0x0020];
    }
    if (cp >= 0x0400 && cp <= 0x045F) {
        return &cyrGlyphs[cp - 0x0400];
    }
    if (!asciiGlyphs.empty()) {
        return &asciiGlyphs['?' - 0x0020];
    }
    return nullptr;
}

void GameUISystem::clearRuntime() {
    runtimeElements.clear();
    clickedIds.clear();
    nextRuntimeId = 100001;
}

int GameUISystem::createRuntimeElement(const std::string& name, const UIElementComponent& comp) {
    RuntimeUIElement el;
    el.id = nextRuntimeId++;
    el.name = name;
    el.comp = comp;
    el.comp.enabled = true;
    runtimeElements.push_back(std::move(el));
    return runtimeElements.back().id;
}

RuntimeUIElement* GameUISystem::findRuntimeById(int id) {
    for (auto& e : runtimeElements) if (e.id == id) return &e;
    return nullptr;
}

RuntimeUIElement* GameUISystem::findRuntimeByName(const std::string& name) {
    for (auto& e : runtimeElements) if (e.name == name) return &e;
    return nullptr;
}

bool GameUISystem::removeRuntimeById(int id) {
    for (auto it = runtimeElements.begin(); it != runtimeElements.end(); ++it) {
        if (it->id == id) {
            runtimeElements.erase(it);
            return true;
        }
    }
    return false;
}

UIElementComponent* GameUISystem::resolveElement(World* world, int id) {
    if (id >= 100000) {
        if (auto* r = findRuntimeById(id)) return &r->comp;
        return nullptr;
    }
    if (world) {
        if (auto* o = world->findById(id)) {
            if (o->ui.enabled) return &o->ui;
        }
    }
    return nullptr;
}

int GameUISystem::findAnyByName(World* world, const std::string& name) {
    if (auto* r = findRuntimeByName(name)) return r->id;
    if (world) {
        if (auto* o = world->findByName(name)) {
            if (o->ui.enabled) return o->id;
        }
    }
    return 0;
}

UIRect GameUISystem::computeRect(const UIElementComponent& c, int vw, int vh) {
    UIRect r;
    r.w = c.size.x;
    r.h = c.size.y;

    float ax = 0.0f, ay = 0.0f;
    switch (c.anchor) {
        case UIAnchor::TopLeft:      ax = 0.0f; ay = 0.0f; break;
        case UIAnchor::TopCenter:    ax = vw * 0.5f - r.w * 0.5f; ay = 0.0f; break;
        case UIAnchor::TopRight:     ax = static_cast<float>(vw) - r.w; ay = 0.0f; break;
        case UIAnchor::MiddleLeft:   ax = 0.0f; ay = vh * 0.5f - r.h * 0.5f; break;
        case UIAnchor::Center:       ax = vw * 0.5f - r.w * 0.5f; ay = vh * 0.5f - r.h * 0.5f; break;
        case UIAnchor::MiddleRight:  ax = static_cast<float>(vw) - r.w; ay = vh * 0.5f - r.h * 0.5f; break;
        case UIAnchor::BottomLeft:   ax = 0.0f; ay = static_cast<float>(vh) - r.h; break;
        case UIAnchor::BottomCenter: ax = vw * 0.5f - r.w * 0.5f; ay = static_cast<float>(vh) - r.h; break;
        case UIAnchor::BottomRight:  ax = static_cast<float>(vw) - r.w; ay = static_cast<float>(vh) - r.h; break;
    }

    r.x = ax + c.pos.x;
    r.y = ay + c.pos.y;
    return r;
}

bool GameUISystem::updateInput(World& world, int vw, int vh, float mouseX, float mouseY,
                               bool mouseDown, bool mouseClicked, bool allowInteraction) {
    lastVW = std::max(1, vw);
    lastVH = std::max(1, vh);
    bool consumed = false;

    auto processButton = [&](int id, UIElementComponent& c) {
        c.clicked = false;
        if (!allowInteraction || !c.enabled || !c.visible || c.type != UIElementType::Button) {
            c.hovered = false;
            return;
        }
        UIRect rect = computeRect(c, lastVW, lastVH);
        bool inside = (mouseX >= rect.x && mouseX <= rect.x + rect.w &&
                       mouseY >= rect.y && mouseY <= rect.y + rect.h);
        c.hovered = inside;
        if (inside) {
            if (mouseClicked) {
                c.clicked = true;
                clickedIds.push_back(id);
                consumed = true;
            } else if (mouseDown) {
                consumed = true;
            }
        }
    };

    for (auto& obj : world.getObjectsMutable()) {
        if (!world.isGloballyActive(obj.id)) {
            obj.ui.hovered = false;
            obj.ui.clicked = false;
            continue;
        }
        processButton(obj.id, obj.ui);
    }
    for (auto& r : runtimeElements) {
        processButton(r.id, r.comp);
    }
    return consumed;
}

std::vector<int> GameUISystem::consumeClickedIds() {
    std::vector<int> out = std::move(clickedIds);
    clickedIds.clear();
    return out;
}

float GameUISystem::measureLineWidth(const std::string& line, float scale) const {
    float w = 0.0f;
    size_t i = 0;
    while (i < line.size()) {
        uint32_t cp = decodeUtf8(line, i);
        if (const GlyphData* g = getGlyph(cp)) {
            w += g->xadvance * scale;
        }
    }
    return w;
}

void GameUISystem::drawRect(const glm::mat4& proj, float x, float y, float w, float h,
                            const glm::vec4& color, const glm::vec4& borderCol, float borderW,
                            float radius, unsigned int texId) {
    if (w <= 0.5f || h <= 0.5f || (color.a <= 0.002f && borderCol.a <= 0.002f)) return;
    uiShader->setMat4("uProjection", proj);
    uiShader->setInt("uMode", 0);
    uiShader->setVec2("uPos", glm::vec2(x, y));
    uiShader->setVec2("uSize", glm::vec2(w, h));
    uiShader->setVec4("uUVRect", glm::vec4(0.0f, 0.0f, 1.0f, 1.0f));
    uiShader->setVec4("uColor", color);
    uiShader->setVec4("uBorderColor", borderCol);
    uiShader->setFloat("uRadius", radius);
    uiShader->setFloat("uBorderWidth", borderW);
    if (texId != 0) {
        glActiveTexture(GL_TEXTURE0);
        glBindTexture(GL_TEXTURE_2D, texId);
        uiShader->setInt("uTex", 0);
        uiShader->setInt("uUseTex", 1);
    } else {
        uiShader->setInt("uUseTex", 0);
    }
    glDrawArrays(GL_TRIANGLES, 0, 6);
}

void GameUISystem::drawTextBlock(const glm::mat4& proj, const UIElementComponent& c, const UIRect& rect) {
    if (!fontLoaded || fontTex == 0 || c.text.empty() || c.textColor.a <= 0.002f) return;

    float scale = std::max(6.0f, c.fontSize) / bakedFontSize;
    float lineStep = (fontAscent - fontDescent + fontLineGap) * scale;

    std::vector<std::string> lines;
    {
        std::stringstream ss(c.text);
        std::string item;
        while (std::getline(ss, item, '\n')) {
            if (!item.empty() && item.back() == '\r') item.pop_back();
            lines.push_back(item);
        }
        if (lines.empty()) lines.push_back("");
    }

    float totalH = static_cast<float>(lines.size()) * lineStep;
    float startY = rect.y + (rect.h - totalH) * 0.5f + fontAscent * scale;
    if (c.type == UIElementType::Text && rect.h <= 0.0f) {
        startY = rect.y + fontAscent * scale;
    }

    glActiveTexture(GL_TEXTURE0);
    glBindTexture(GL_TEXTURE_2D, fontTex);
    uiShader->setMat4("uProjection", proj);
    uiShader->setInt("uMode", 1);
    uiShader->setInt("uTex", 0);
    uiShader->setInt("uUseTex", 1);

    const float invAtlas = 1.0f / 1024.0f;

    auto renderPass = [&](float offX, float offY, const glm::vec4& col) {
        uiShader->setVec4("uColor", col);
        for (size_t li = 0; li < lines.size(); ++li) {
            const std::string& line = lines[li];
            float lineW = measureLineWidth(line, scale);
            float curX = rect.x + offX;
            if (c.textAlign == UITextAlign::Center) curX = rect.x + (rect.w - lineW) * 0.5f + offX;
            else if (c.textAlign == UITextAlign::Right) curX = rect.x + rect.w - lineW + offX;

            float baselineY = startY + static_cast<float>(li) * lineStep + offY;
            size_t idx = 0;
            while (idx < line.size()) {
                uint32_t cp = decodeUtf8(line, idx);
                const GlyphData* g = getGlyph(cp);
                if (!g) continue;

                float gx = curX + g->xoff * scale;
                float gy = baselineY + g->yoff * scale;
                float gw = (g->xoff2 - g->xoff) * scale;
                float gh = (g->yoff2 - g->yoff) * scale;

                if (gw > 0.1f && gh > 0.1f) {
                    float u0 = static_cast<float>(g->x0) * invAtlas;
                    float v0 = static_cast<float>(g->y0) * invAtlas;
                    float u1 = static_cast<float>(g->x1) * invAtlas;
                    float v1 = static_cast<float>(g->y1) * invAtlas;
                    uiShader->setVec2("uPos", glm::vec2(gx, gy));
                    uiShader->setVec2("uSize", glm::vec2(gw, gh));
                    uiShader->setVec4("uUVRect", glm::vec4(u0, v0, u1, v1));
                    glDrawArrays(GL_TRIANGLES, 0, 6);
                }
                curX += g->xadvance * scale;
            }
        }
    };

    // Crisp drop shadow + main glyph pass
    renderPass(1.5f, 1.5f, glm::vec4(0.0f, 0.0f, 0.0f, c.textColor.a * 0.65f));
    renderPass(0.0f, 0.0f, c.textColor);
}

void GameUISystem::renderSingleElement(const glm::mat4& proj, RenderSystem& renderer,
                                       const UIElementComponent& c, int vw, int vh) {
    UIRect rect = computeRect(c, vw, vh);
    switch (c.type) {
        case UIElementType::Panel: {
            drawRect(proj, rect.x, rect.y, rect.w, rect.h, c.bgColor, c.borderColor, c.borderWidth, c.cornerRadius);
            break;
        }
        case UIElementType::Text: {
            drawTextBlock(proj, c, rect);
            break;
        }
        case UIElementType::Image: {
            unsigned int tex = c.texturePath.empty() ? 0 : renderer.getOrLoadTexture2D(c.texturePath);
            drawRect(proj, rect.x, rect.y, rect.w, rect.h, c.textColor, c.borderColor, c.borderWidth, c.cornerRadius, tex);
            break;
        }
        case UIElementType::Button: {
            glm::vec4 btnBg = c.bgColor;
            if (c.clicked) btnBg = c.fillColor;
            else if (c.hovered) btnBg = glm::mix(c.bgColor, c.fillColor, 0.55f);
            drawRect(proj, rect.x, rect.y, rect.w, rect.h, btnBg, c.borderColor, c.borderWidth, c.cornerRadius);
            drawTextBlock(proj, c, rect);
            break;
        }
        case UIElementType::ProgressBar: {
            drawRect(proj, rect.x, rect.y, rect.w, rect.h, c.bgColor, c.borderColor, c.borderWidth, c.cornerRadius);
            float pad = std::max(0.0f, c.borderWidth);
            float innerW = std::max(0.0f, rect.w - pad * 2.0f) * std::clamp(c.value, 0.0f, 1.0f);
            float innerH = std::max(0.0f, rect.h - pad * 2.0f);
            if (innerW > 0.5f && innerH > 0.5f) {
                drawRect(proj, rect.x + pad, rect.y + pad, innerW, innerH, c.fillColor, glm::vec4(0.0f), 0.0f,
                         std::max(0.0f, c.cornerRadius - pad));
            }
            if (!c.text.empty()) {
                drawTextBlock(proj, c, rect);
            }
            break;
        }
    }
}

void GameUISystem::render(const World& world, RenderSystem& renderer, int vw, int vh) {
    if (!uiShader || !quadVAO || vw <= 0 || vh <= 0) return;
    lastVW = vw;
    lastVH = vh;

    struct DrawItem {
        int zOrder = 0;
        const UIElementComponent* comp = nullptr;
    };
    std::vector<DrawItem> items;

    for (const auto& obj : world.getObjects()) {
        if (world.isGloballyActive(obj.id) && obj.ui.enabled && obj.ui.visible) {
            items.push_back({ obj.ui.zOrder, &obj.ui });
        }
    }
    for (const auto& r : runtimeElements) {
        if (r.comp.enabled && r.comp.visible) {
            items.push_back({ r.comp.zOrder, &r.comp });
        }
    }
    if (items.empty()) return;

    std::stable_sort(items.begin(), items.end(), [](const DrawItem& a, const DrawItem& b) {
        return a.zOrder < b.zOrder;
    });

    glm::mat4 proj = glm::ortho(0.0f, static_cast<float>(vw), static_cast<float>(vh), 0.0f, -1.0f, 1.0f);

    glDisable(GL_DEPTH_TEST);
    glDisable(GL_CULL_FACE);
    glEnable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);

    uiShader->use();
    glBindVertexArray(quadVAO);

    for (const auto& item : items) {
        renderSingleElement(proj, renderer, *item.comp, vw, vh);
    }

    glBindVertexArray(0);
    glEnable(GL_DEPTH_TEST);
}

} // namespace Flux
