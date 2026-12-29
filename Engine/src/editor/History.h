#pragma once
#include "renderer/RenderSettings.h"
#include "scene/World.h"
#include <variant>
#include <deque>
#include <optional>

namespace Flux {
class LuaEngine;
class RenderSystem;

// Most edits affect a single object. Keep authoring values only and
// reacquire the live object by id whenever the history cursor moves.
class History {
public:
    struct Properties : SceneObject {
        explicit Properties(const SceneObject&);
        bool changed(const SceneObject&) const;
        void apply(World&,SceneObject&) const;
    };
    struct Appearance {
        RenderSettings render;
        glm::vec3 lightPos,lightColor,gravity;
        float intensity;
        Appearance(const World&,const RenderSettings&);
        bool changed(const World&,const RenderSettings&) const;
        void apply(World&,RenderSystem&) const;
    };
    void structural(const World&);
    void edit(Properties before,unsigned widget=0);
    void edit(Appearance before,unsigned widget=0);
    bool exchange(World&,RenderSystem&,LuaEngine&,bool redo);
    void finish(){gesture=0;}
    void clear();
    bool canUndo() const{return !past.empty();}
    bool canRedo() const{return !future.empty();}
    size_t serial() const{return revision;}
    size_t steps() const{return past.size();}
    bool dirty() const{return state!=saved;}
    void markSaved(){finish();saved=state;}
private:
    using Record=std::variant<Properties,Appearance,WorldSnapshot>;
    std::deque<Record> past,future;
    std::deque<size_t> undoStates,redoStates;
    size_t state=0,saved=0;
    size_t revision=0;
    unsigned gesture=0;
    void append(Record,unsigned);
};
} // namespace Flux
