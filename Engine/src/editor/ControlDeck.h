#pragma once
#include <string>
#include <unordered_set>
#include <utility>
#include <vector>

class Camera;
namespace Flux {
class World;
class RenderSystem;
struct SceneObject;
namespace Studio {
struct Telemetry;

struct ControlDeck {
    enum Page { Scene, Rendering, Physics, Lighting, Debug, Settings, Pinned };
    int tab=Rendering;
    std::unordered_set<std::string> pins;
    std::string keys="WERFGH";
    int listening=-1;

    using Catalog=std::vector<std::pair<std::string,std::string>>;
    Catalog catalog(bool environment,const SceneObject*) const;
    void reveal(const std::string& id);
    void draw(World&,RenderSystem&,SceneObject*,Telemetry&,bool& blur,float& uiScale,
              bool& snap,float& move,float& rotate,float& scale,Camera& cam);

private:
    std::string target,conflict;
    float flash=0;
};
} // namespace Studio
} // namespace Flux
