#pragma once
#include <glm/glm.hpp>
#include <array>
#include <vector>
#include <string>

namespace Flux {

// Stable file identifiers are the lower-case names in the registry, never enum ordinals.
// Each node has a single typed output. A zero input ID uses the corresponding local value.
class MaterialGraph {
public:
    enum class Kind {
        Surface, Color, Number, UV, Object, World, Normal, Time, Albedo, Image,
        Tile, Noise, Cells, Checker, Stripes, Fresnel, Sine, Add, Subtract, Multiply,
        Divide, Power, Blend, Ramp, Invert, Clamp, Dot, Channel, Count
    };
    enum class Type { None, Value, Color, Vector, Any };
    struct Port {
        const char* label=nullptr;
        Type type=Type::Value;
        glm::vec3 initial{0};
        float minimum=0,maximum=1;
        bool editable=true;
        bool linkable=true;
    };
    static constexpr int Ports=5,MaxNodes=96,MaxImages=8;
    struct Spec {
        const char* key;
        const char* label;
        const char* group;
        Type result;
        std::array<Port,Ports> inputs;
        int count()const{
            int i=0;
            while(i<Ports && inputs[i].label)++i;
            return i;
        }
    };
    struct Node {
        int id=0;
        Kind kind=Kind::Number;
        glm::vec2 pos{0};
        std::array<int,Ports> from{};
        std::array<glm::vec3,Ports> value{};
        std::string texture;
        const Spec& spec()const{return describe(kind);}
    };
    struct Code {
        std::string functions,body;
        std::vector<glm::vec3> parameters;
        std::vector<std::string> images;
        bool animated=false;
        bool inject(std::string& fragment,std::string& error)const;
    };
    static const Spec& describe(Kind);
    static bool validFile(const std::string& file);
    static const char* presetName(int index);
    static constexpr int Presets=6;
    static MaterialGraph example(int index);
    static MaterialGraph plain(glm::vec3 color,float rough,float metal,glm::vec3 glow);
    std::vector<Node> nodes;
    Node* get(int id);
    const Node* get(int id)const;
    int add(Kind,glm::vec2 pos);
    int duplicate(int id);
    bool remove(int id);
    bool connect(int source,int target,int port,std::string& error);
    bool validate(std::string& error)const;
    bool compile(Code&,std::string& error)const;
    std::string serialize()const;
    bool parse(const std::string& text,std::string& error);
    bool load(const std::string& path,std::string& error);
};

} // namespace Flux
