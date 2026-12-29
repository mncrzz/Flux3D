#include "scripting/LuaEngine.h"
#include "scene/World.h"
#include "audio/AudioEngine.h"
#include "renderer/RenderSystem.h"
#include "renderer/EnvironmentRenderer.h"
#include "ui/GameUISystem.h"
#include "camera.h"

extern "C" {
#include <lua.h>
#include <lualib.h>
#include <lauxlib.h>
}

#include <GLFW/glfw3.h>
#include <algorithm>
#include <cmath>
#include <fstream>
#include <sstream>
#include <iostream>
#include <filesystem>
#include <unordered_set>

namespace Flux {

static const char* REGISTRY_KEY = "FluxLuaEnginePtr";

namespace {
const char* errorMessage(lua_State* state){
    const char* text=lua_tostring(state,-1);
    return text?text:"Lua raised a non-string error";
}

UIAnchor parseAnchorStr(const char* str) {
    if (!str) return UIAnchor::TopLeft;
    std::string s(str);
    for (char& c : s) c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
    if (s == "top-center" || s == "topcenter") return UIAnchor::TopCenter;
    if (s == "top-right" || s == "topright") return UIAnchor::TopRight;
    if (s == "middle-left" || s == "middleleft") return UIAnchor::MiddleLeft;
    if (s == "center") return UIAnchor::Center;
    if (s == "middle-right" || s == "middleright") return UIAnchor::MiddleRight;
    if (s == "bottom-left" || s == "bottomleft") return UIAnchor::BottomLeft;
    if (s == "bottom-center" || s == "bottomcenter") return UIAnchor::BottomCenter;
    if (s == "bottom-right" || s == "bottomright") return UIAnchor::BottomRight;
    return UIAnchor::TopLeft;
}

UITextAlign parseAlignStr(const char* str) {
    if (!str) return UITextAlign::Center;
    std::string s(str);
    for (char& c : s) c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
    if (s == "left") return UITextAlign::Left;
    if (s == "right") return UITextAlign::Right;
    return UITextAlign::Center;
}

bool parseEffectTypeStr(const char* str, CameraEffectType& outType) {
    if (!str) return false;
    std::string s(str);
    for (char& c : s) c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
    if (s == "vignette") { outType = CameraEffectType::Vignette; return true; }
    if (s == "chromatic" || s == "chromaticaberration") { outType = CameraEffectType::ChromaticAberration; return true; }
    if (s == "grain" || s == "filmgrain") { outType = CameraEffectType::FilmGrain; return true; }
    if (s == "fisheye" || s == "lensdistortion") { outType = CameraEffectType::LensDistortion; return true; }
    if (s == "bloom" || s == "glow") { outType = CameraEffectType::Bloom; return true; }
    if (s == "colorgrading" || s == "color") { outType = CameraEffectType::ColorGrading; return true; }
    if (s == "pixelate" || s == "crt" || s == "pixelatecrt") { outType = CameraEffectType::PixelateCRT; return true; }
    if (s == "letterbox") { outType = CameraEffectType::Letterbox; return true; }
    if (s == "nightvision" || s == "nvg") { outType = CameraEffectType::NightVision; return true; }
    if (s == "sharpen") { outType = CameraEffectType::Sharpen; return true; }
    if (s == "radialblur" || s == "blur") { outType = CameraEffectType::RadialBlur; return true; }
    return false;
}

SceneObject* findActiveCameraObject(World* world) {
    if (!world) return nullptr;
    SceneObject* fallback = nullptr;
    for (auto& o : world->getObjectsMutable()) {
        if (o.active && o.camera.enabled) {
            if (o.camera.isMainCamera) return &o;
            if (!fallback) fallback = &o;
        }
    }
    return fallback;
}

} // namespace

LuaEngine::~LuaEngine() {
    shutdown();
}

bool LuaEngine::initialize(World* world, Camera* camera, GLFWwindow* window) {
    worldRef = world;
    cameraRef = camera;
    windowRef = window;
    L = luaL_newstate();
    if (!L) return false;
    luaL_openlibs(L);

    lua_pushlightuserdata(L, this);
    lua_setfield(L, LUA_REGISTRYINDEX, REGISTRY_KEY);

    registerBindings();
    appendLog("[Lua 5.4] Ready.");
    return true;
}

void LuaEngine::shutdown() {
    resetObjectScripts();
    if (L) {
        lua_close(L);
        L = nullptr;
    }
    updateActive = false;
}

void LuaEngine::resetObjectScripts() {
    if (L) {
        for (auto& kv : objectScripts) {
            if (kv.second.envRef != -1) {
                luaL_unref(L, LUA_REGISTRYINDEX, kv.second.envRef);
            }
        }
        for (auto& kv : uiClickCallbacks) {
            if (kv.second != -1) {
                luaL_unref(L, LUA_REGISTRYINDEX, kv.second);
            }
        }
    }
    objectScripts.clear();
    uiClickCallbacks.clear();
    pendingDestroyIds.clear();
    pendingSceneLoad.clear();
    pendingCursorLock = -1;
}

LuaEngine* LuaEngine::getInstance(lua_State* state) {
    lua_getfield(state, LUA_REGISTRYINDEX, REGISTRY_KEY);
    auto* ptr = static_cast<LuaEngine*>(lua_touserdata(state, -1));
    lua_pop(state, 1);
    return ptr;
}

void LuaEngine::appendLog(const std::string& msg) {
    if(trace)std::cout<<msg<<std::endl;
    logLines.push_back(msg);
    if (logLines.size() > 200) {
        logLines.erase(logLines.begin());
    }
}

std::string LuaEngine::assetPath(const char* path)const{
    std::string file=path;
    if(renderRef && file.rfind("Assets/",0)==0)
        return renderRef->getSettings().assetRoot+file.substr(6);
    return file;
}

void LuaEngine::registerBindings() {
    lua_pushcfunction(L, [](lua_State* s) -> int {
        LuaEngine* eng = getInstance(s);
        int n = lua_gettop(s);
        std::ostringstream oss;
        for (int i = 1; i <= n; ++i) {
            if (i > 1) oss << "\t";
            const char* str = luaL_tolstring(s, i, nullptr);
            if (str) oss << str;
            lua_pop(s, 1);
        }
        if (eng) eng->appendLog(oss.str());
        return 0;
    });
    lua_setglobal(L, "print");

    // scene table
    lua_newtable(L);

    lua_pushcfunction(L, [](lua_State* s) -> int {
        LuaEngine* eng = getInstance(s);
        const char* name = luaL_checkstring(s, 1);
        float x = static_cast<float>(luaL_checknumber(s, 2));
        float y = static_cast<float>(luaL_checknumber(s, 3));
        float z = static_cast<float>(luaL_checknumber(s, 4));
        float size = static_cast<float>(luaL_optnumber(s, 5, 1.0));
        float mass = static_cast<float>(luaL_optnumber(s, 6, 1.0));
        if (eng && eng->worldRef) {
            auto* obj = eng->worldRef->createObject(name, ObjectShape::Box, glm::vec3(x, y, z), glm::vec3(size));
            if (mass > 0.0f) eng->worldRef->enablePhysics(*obj, mass);
        }
        return 0;
    });
    lua_setfield(L, -2, "spawnBox");

    lua_pushcfunction(L, [](lua_State* s) -> int {
        LuaEngine* eng = getInstance(s);
        const char* name = luaL_checkstring(s, 1);
        float x = static_cast<float>(luaL_checknumber(s, 2));
        float y = static_cast<float>(luaL_checknumber(s, 3));
        float z = static_cast<float>(luaL_checknumber(s, 4));
        float diameter = static_cast<float>(luaL_optnumber(s, 5, 1.0));
        float mass = static_cast<float>(luaL_optnumber(s, 6, 1.0));
        if (eng && eng->worldRef) {
            auto* obj = eng->worldRef->createObject(name, ObjectShape::Sphere, glm::vec3(x, y, z), glm::vec3(diameter));
            if (mass > 0.0f) eng->worldRef->enablePhysics(*obj, mass);
        }
        return 0;
    });
    lua_setfield(L, -2, "spawnSphere");

    lua_pushcfunction(L, [](lua_State* s) -> int {
        LuaEngine* eng = getInstance(s);
        const char* name = luaL_checkstring(s, 1);
        const char* path = luaL_checkstring(s, 2);
        float x = static_cast<float>(luaL_checknumber(s, 3));
        float y = static_cast<float>(luaL_checknumber(s, 4));
        float z = static_cast<float>(luaL_checknumber(s, 5));
        float sc = static_cast<float>(luaL_optnumber(s, 6, 1.0));
        if (eng && eng->worldRef) {
            auto* obj = eng->worldRef->createObject(name, ObjectShape::CustomModel, glm::vec3(x, y, z), glm::vec3(sc));
            obj->mesh.modelPath = path;
            obj->mesh.albedo = glm::vec3(1.0f);
        }
        return 0;
    });
    lua_setfield(L, -2, "spawnModel");

    lua_pushcfunction(L, [](lua_State* s) -> int {
        LuaEngine* eng = getInstance(s);
        const char* name = luaL_checkstring(s, 1);
        int id = 0;
        if (eng && eng->worldRef) {
            if (auto* obj = eng->worldRef->findByName(name)) id = obj->id;
        }
        lua_pushinteger(s, id);
        return 1;
    });
    lua_setfield(L, -2, "find");

    lua_pushcfunction(L, [](lua_State* s) -> int {
        auto* eng = getInstance(s);
        const char* name = luaL_checkstring(s, 1);
        lua_newtable(s);
        if (!eng || !eng->worldRef) return 1;
        int index = 0;
        for (const auto& obj : eng->worldRef->getObjects()) {
            if (obj.name != name || !eng->worldRef->isGloballyActive(obj.id)) continue;
            eng->pushSelfTable(obj.id, obj.name);
            if (s != eng->L) lua_xmove(eng->L, s, 1);
            lua_rawseti(s, -2, ++index);
        }
        return 1;
    });
    lua_setfield(L, -2, "findAll");

    lua_pushcfunction(L, [](lua_State* s) -> int {
        LuaEngine* eng = getInstance(s);
        const char* name = luaL_checkstring(s, 1);
        if (eng && eng->worldRef) {
            if (auto* obj = eng->worldRef->findByName(name)) {
                eng->pendingDestroyIds.push_back(obj->id);
            }
        }
        return 0;
    });
    lua_setfield(L, -2, "destroy");

    lua_pushcfunction(L, [](lua_State* s) -> int {
        LuaEngine* eng = getInstance(s);
        const char* name = luaL_checkstring(s, 1);
        bool active = (lua_toboolean(s, 2) != 0);
        if (eng && eng->worldRef) {
            eng->worldRef->setObjectActive(eng->worldRef->findByName(name),active);
        }
        return 0;
    });
    lua_setfield(L, -2, "setActive");

    lua_pushcfunction(L, [](lua_State* s) -> int {
        LuaEngine* eng = getInstance(s);
        const char* name = luaL_checkstring(s, 1);
        float x = static_cast<float>(luaL_checknumber(s, 2));
        float y = static_cast<float>(luaL_checknumber(s, 3));
        float z = static_cast<float>(luaL_checknumber(s, 4));
        if (eng && eng->worldRef) {
            if (auto* obj = eng->worldRef->findByName(name)) {
                eng->worldRef->setObjectPosition(obj, glm::vec3(x, y, z));
            }
        }
        return 0;
    });
    lua_setfield(L, -2, "setPosition");

    lua_pushcfunction(L, [](lua_State* s) -> int {
        LuaEngine* eng = getInstance(s);
        const char* name = luaL_checkstring(s, 1);
        if (eng && eng->worldRef) {
            if (auto* obj = eng->worldRef->findByName(name)) {
                lua_pushnumber(s, obj->position.x);
                lua_pushnumber(s, obj->position.y);
                lua_pushnumber(s, obj->position.z);
                return 3;
            }
        }
        lua_pushnumber(s, 0); lua_pushnumber(s, 0); lua_pushnumber(s, 0);
        return 3;
    });
    lua_setfield(L, -2, "getPosition");

    lua_pushcfunction(L, [](lua_State* s) -> int {
        LuaEngine* eng = getInstance(s);
        const char* name = luaL_checkstring(s, 1);
        float rx = static_cast<float>(luaL_checknumber(s, 2));
        float ry = static_cast<float>(luaL_checknumber(s, 3));
        float rz = static_cast<float>(luaL_checknumber(s, 4));
        if (eng && eng->worldRef) {
            if (auto* obj = eng->worldRef->findByName(name)) {
                eng->worldRef->setObjectRotation(obj, glm::vec3(rx, ry, rz));
            }
        }
        return 0;
    });
    lua_setfield(L, -2, "setRotation");

    lua_pushcfunction(L, [](lua_State* s) -> int {
        LuaEngine* eng = getInstance(s);
        const char* name = luaL_checkstring(s, 1);
        if (eng && eng->worldRef) {
            if (auto* obj = eng->worldRef->findByName(name)) {
                lua_pushnumber(s, obj->rotation.x);
                lua_pushnumber(s, obj->rotation.y);
                lua_pushnumber(s, obj->rotation.z);
                return 3;
            }
        }
        lua_pushnumber(s, 0); lua_pushnumber(s, 0); lua_pushnumber(s, 0);
        return 3;
    });
    lua_setfield(L, -2, "getRotation");

    lua_pushcfunction(L, [](lua_State* s) -> int {
        LuaEngine* eng = getInstance(s);
        const char* name = luaL_checkstring(s, 1);
        float sx = static_cast<float>(luaL_checknumber(s, 2));
        float sy = static_cast<float>(luaL_checknumber(s, 3));
        float sz = static_cast<float>(luaL_checknumber(s, 4));
        if (eng && eng->worldRef) {
            if (auto* obj = eng->worldRef->findByName(name)) {
                eng->worldRef->setObjectScale(obj,glm::max(glm::vec3(.01f),glm::vec3(sx,sy,sz)));
            }
        }
        return 0;
    });
    lua_setfield(L, -2, "setScale");

    lua_pushcfunction(L, [](lua_State* s) -> int {
        LuaEngine* eng = getInstance(s);
        const char* name = luaL_checkstring(s, 1);
        if (eng && eng->worldRef) {
            if (auto* obj = eng->worldRef->findByName(name)) {
                lua_pushnumber(s, obj->scale.x);
                lua_pushnumber(s, obj->scale.y);
                lua_pushnumber(s, obj->scale.z);
                return 3;
            }
        }
        lua_pushnumber(s, 1); lua_pushnumber(s, 1); lua_pushnumber(s, 1);
        return 3;
    });
    lua_setfield(L, -2, "getScale");

    lua_pushcfunction(L, [](lua_State* s) -> int {
        LuaEngine* eng = getInstance(s);
        const char* name = luaL_checkstring(s, 1);
        float r = static_cast<float>(luaL_checknumber(s, 2));
        float g = static_cast<float>(luaL_checknumber(s, 3));
        float b = static_cast<float>(luaL_checknumber(s, 4));
        if (eng && eng->worldRef) {
            if (auto* obj = eng->worldRef->findByName(name)) {
                obj->mesh.albedo = glm::vec3(r, g, b);
            }
        }
        return 0;
    });
    lua_setfield(L, -2, "setColor");

    lua_pushcfunction(L, [](lua_State* s) -> int {
        LuaEngine* eng = getInstance(s);
        const char* name = luaL_checkstring(s, 1);
        float ix = static_cast<float>(luaL_checknumber(s, 2));
        float iy = static_cast<float>(luaL_checknumber(s, 3));
        float iz = static_cast<float>(luaL_checknumber(s, 4));
        if (eng && eng->worldRef) {
            if (auto* obj = eng->worldRef->findByName(name)) {
                eng->worldRef->applyImpulse(obj, glm::vec3(ix, iy, iz));
            }
        }
        return 0;
    });
    lua_setfield(L, -2, "applyImpulse");

    lua_pushcfunction(L, [](lua_State* s) -> int {
        LuaEngine* eng = getInstance(s);
        float gx = static_cast<float>(luaL_checknumber(s, 1));
        float gy = static_cast<float>(luaL_checknumber(s, 2));
        float gz = static_cast<float>(luaL_checknumber(s, 3));
        if (eng && eng->worldRef) eng->worldRef->setGravity(glm::vec3(gx, gy, gz));
        return 0;
    });
    lua_setfield(L, -2, "setGravity");

    lua_pushcfunction(L, [](lua_State* s) -> int {
        LuaEngine* eng = getInstance(s);
        if (eng && eng->worldRef) eng->worldRef->clearDynamicObjects();
        return 0;
    });
    lua_setfield(L, -2, "clearDynamic");

    lua_pushcfunction(L, [](lua_State* s) -> int {
        LuaEngine* eng = getInstance(s);
        const char* name = luaL_checkstring(s, 1);
        int shapeInt = static_cast<int>(luaL_optinteger(s, 2, 1));
        float x = static_cast<float>(luaL_optnumber(s, 3, 0.0));
        float y = static_cast<float>(luaL_optnumber(s, 4, 0.0));
        float z = static_cast<float>(luaL_optnumber(s, 5, 0.0));
        if (eng && eng->worldRef) {
            auto* obj = eng->worldRef->createObject(name, static_cast<ObjectShape>(shapeInt), glm::vec3(x, y, z));
            if (obj) {
                lua_pushinteger(s, obj->id);
                return 1;
            }
        }
        lua_pushnil(s);
        return 1;
    });
    lua_setfield(L, -2, "spawn");

    lua_pushcfunction(L, [](lua_State* s) -> int {
        LuaEngine* eng = getInstance(s);
        int id = static_cast<int>(luaL_checkinteger(s, 1));
        if (eng && eng->worldRef) eng->worldRef->deleteObject(id);
        return 0;
    });
    lua_setfield(L, -2, "destroy");

    lua_pushcfunction(L, [](lua_State* s) -> int {
        LuaEngine* eng = getInstance(s);
        float x = static_cast<float>(luaL_optnumber(s, 1, 0.0));
        float y = static_cast<float>(luaL_optnumber(s, 2, 2.0));
        float z = static_cast<float>(luaL_optnumber(s, 3, 0.0));
        if (eng && eng->worldRef) {
            auto* rd = eng->worldRef->spawnRagdoll(glm::vec3(x, y, z));
            if (rd) {
                lua_pushinteger(s, rd->id);
                return 1;
            }
        }
        lua_pushnil(s);
        return 1;
    });
    lua_setfield(L, -2, "spawnRagdoll");

    lua_pushcfunction(L, [](lua_State* s) -> int {
        LuaEngine* eng = getInstance(s);
        float x = static_cast<float>(luaL_optnumber(s, 1, 0.0));
        float y = static_cast<float>(luaL_optnumber(s, 2, 3.0));
        float z = static_cast<float>(luaL_optnumber(s, 3, 0.0));
        bool sphere = lua_isboolean(s, 4) ? (lua_toboolean(s, 4) != 0) : false;
        float size = static_cast<float>(luaL_optnumber(s, 5, 1.6));
        if (eng && eng->worldRef) {
            auto* j = eng->worldRef->spawnJelly(glm::vec3(x, y, z), sphere, size);
            if (j) { lua_pushinteger(s, j->id); return 1; }
        }
        lua_pushnil(s);
        return 1;
    });
    lua_setfield(L, -2, "spawnJelly");

    lua_pushcfunction(L, [](lua_State* s) -> int {
        LuaEngine* eng = getInstance(s);
        float x = static_cast<float>(luaL_optnumber(s, 1, 0.0));
        float y = static_cast<float>(luaL_optnumber(s, 2, 3.5));
        float z = static_cast<float>(luaL_optnumber(s, 3, 0.0));
        bool tramp = lua_isboolean(s, 4) ? (lua_toboolean(s, 4) != 0) : false;
        if (eng && eng->worldRef) {
            auto* c = eng->worldRef->spawnCloth(glm::vec3(x, y, z), tramp);
            if (c) { lua_pushinteger(s, c->id); return 1; }
        }
        lua_pushnil(s);
        return 1;
    });
    lua_setfield(L, -2, "spawnCloth");

    lua_pushcfunction(L, [](lua_State* s) -> int {
        LuaEngine* eng = getInstance(s);
        float x = static_cast<float>(luaL_optnumber(s, 1, 0.0));
        float y = static_cast<float>(luaL_optnumber(s, 2, 5.0));
        float z = static_cast<float>(luaL_optnumber(s, 3, 0.0));
        float len = static_cast<float>(luaL_optnumber(s, 4, 3.5));
        if (eng && eng->worldRef) {
            auto* r = eng->worldRef->spawnRope(glm::vec3(x, y, z), len);
            if (r) { lua_pushinteger(s, r->id); return 1; }
        }
        lua_pushnil(s);
        return 1;
    });
    lua_setfield(L, -2, "spawnRope");

    lua_pushcfunction(L, [](lua_State* s) -> int {
        LuaEngine* eng = getInstance(s);
        int id = (eng && eng->worldRef) ? eng->worldRef->getGrabbedObjectId() : 0;
        lua_pushinteger(s, id);
        return 1;
    });
    lua_setfield(L, -2, "getGrabbedObject");

    lua_pushcfunction(L, [](lua_State* s) -> int {
        LuaEngine* eng = getInstance(s);
        if (eng && eng->worldRef) eng->worldRef->releaseGrab();
        return 0;
    });
    lua_setfield(L, -2, "releaseGrab");

    lua_pushcfunction(L, [](lua_State* s) -> int {
        LuaEngine* eng = getInstance(s);
        const char* sc = luaL_checkstring(s, 1);
        if (eng && sc) eng->pendingSceneLoad = sc;
        return 0;
    });
    lua_setfield(L, -2, "loadScene");

    lua_pushcfunction(L, [](lua_State* s) -> int {
        auto* eng=getInstance(s);
        auto number=[&](int i){return static_cast<float>(luaL_checknumber(s,i));};
        const glm::vec3 point(number(1),number(2),number(3));
        const glm::vec3 normal(number(4),number(5),number(6));
        const float size=number(7);
        const float life=number(8);
        const glm::vec4 color(number(9),number(10),number(11),1.f);
        const int owner=static_cast<int>(luaL_optinteger(s,12,0));
        if(eng && eng->worldRef && size>0 && life>0)
            eng->worldRef->spawnDecal(point,normal,glm::vec2(size),{},life,color,owner);
        return 0;
    });
    lua_setfield(L,-2,"decal");
    lua_setglobal(L, "scene");

    // physics table
    lua_newtable(L);
    lua_pushcfunction(L, [](lua_State* s) -> int {
        LuaEngine* eng = getInstance(s);
        float ox = static_cast<float>(luaL_checknumber(s, 1));
        float oy = static_cast<float>(luaL_checknumber(s, 2));
        float oz = static_cast<float>(luaL_checknumber(s, 3));
        float dx = static_cast<float>(luaL_checknumber(s, 4));
        float dy = static_cast<float>(luaL_checknumber(s, 5));
        float dz = static_cast<float>(luaL_checknumber(s, 6));
        float maxDist = static_cast<float>(luaL_optnumber(s, 7, 1000.0));
        if (eng && eng->worldRef) {
            RaycastHit hit = eng->worldRef->raycast(glm::vec3(ox, oy, oz), glm::vec3(dx, dy, dz), maxDist);
            lua_newtable(s);
            lua_pushboolean(s, hit.hit); lua_setfield(s, -2, "hit");
            lua_pushinteger(s, hit.objectId); lua_setfield(s, -2, "id");
            lua_pushnumber(s, hit.distance); lua_setfield(s, -2, "distance");
            lua_pushnumber(s, hit.point.x); lua_setfield(s, -2, "x");
            lua_pushnumber(s, hit.point.y); lua_setfield(s, -2, "y");
            lua_pushnumber(s, hit.point.z); lua_setfield(s, -2, "z");
            lua_pushnumber(s, hit.normal.x); lua_setfield(s, -2, "nx");
            lua_pushnumber(s, hit.normal.y); lua_setfield(s, -2, "ny");
            lua_pushnumber(s, hit.normal.z); lua_setfield(s, -2, "nz");
            return 1;
        }
        lua_pushnil(s);
        return 1;
    });
    lua_setfield(L, -2, "raycast");

    lua_pushcfunction(L, [](lua_State* s) -> int {
        LuaEngine* eng = getInstance(s);
        float x = static_cast<float>(luaL_checknumber(s, 1));
        float y = static_cast<float>(luaL_checknumber(s, 2));
        float z = static_cast<float>(luaL_checknumber(s, 3));
        float radius = static_cast<float>(luaL_optnumber(s, 4, 8.0));
        float force = static_cast<float>(luaL_optnumber(s, 5, 28.0));
        if (eng && eng->worldRef) {
            eng->worldRef->explode(glm::vec3(x, y, z), radius, force);
        }
        return 0;
    });
    lua_setfield(L, -2, "explode");

    lua_pushcfunction(L, [](lua_State* s) -> int {
        LuaEngine* eng = getInstance(s);
        float wx = static_cast<float>(luaL_checknumber(s, 1));
        float wy = static_cast<float>(luaL_checknumber(s, 2));
        float wz = static_cast<float>(luaL_checknumber(s, 3));
        float fx = static_cast<float>(luaL_checknumber(s, 4));
        float fy = static_cast<float>(luaL_checknumber(s, 5));
        float fz = static_cast<float>(luaL_checknumber(s, 6));
        float radius = static_cast<float>(luaL_optnumber(s, 7, 2.5));
        if (eng && eng->worldRef) {
            eng->worldRef->applyForceAt(glm::vec3(wx, wy, wz), glm::vec3(fx, fy, fz), radius);
        }
        return 0;
    });
    lua_setfield(L, -2, "applyForceAt");

    lua_setglobal(L, "physics");

    // softbody table
    lua_newtable(L);
    lua_pushcfunction(L, [](lua_State* s) -> int {
        LuaEngine* eng = getInstance(s);
        SceneObject* o = (eng && eng->worldRef) ? (lua_isinteger(s, 1) ? eng->worldRef->findById((int)lua_tointeger(s, 1)) : eng->worldRef->findByName(luaL_checkstring(s, 1))) : nullptr;
        float v = std::clamp(static_cast<float>(luaL_checknumber(s, 2)), 0.05f, 1.0f);
        if (o && o->softbody.enabled) {
            o->softbody.stiffness = v;
            if (o->softbody.btSoft && o->softbody.btSoft->m_materials.size() > 0) {
                o->softbody.btSoft->m_materials[0]->m_kLST = v;
                o->softbody.btSoft->m_materials[0]->m_kAST = v;
                o->softbody.btSoft->m_materials[0]->m_kVST = v;
            }
        }
        return 0;
    });
    lua_setfield(L, -2, "setStiffness");

    lua_pushcfunction(L, [](lua_State* s) -> int {
        LuaEngine* eng = getInstance(s);
        SceneObject* o = (eng && eng->worldRef) ? (lua_isinteger(s, 1) ? eng->worldRef->findById((int)lua_tointeger(s, 1)) : eng->worldRef->findByName(luaL_checkstring(s, 1))) : nullptr;
        float v = std::clamp(static_cast<float>(luaL_checknumber(s, 2)), 0.0f, 1.0f);
        if (o && o->softbody.enabled) {
            o->softbody.poseMatch = v;
            if (o->softbody.btSoft) o->softbody.btSoft->m_cfg.kMT = v;
        }
        return 0;
    });
    lua_setfield(L, -2, "setPoseMatch");

    lua_pushcfunction(L, [](lua_State* s) -> int {
        LuaEngine* eng = getInstance(s);
        SceneObject* o = (eng && eng->worldRef) ? (lua_isinteger(s, 1) ? eng->worldRef->findById((int)lua_tointeger(s, 1)) : eng->worldRef->findByName(luaL_checkstring(s, 1))) : nullptr;
        float v = static_cast<float>(luaL_checknumber(s, 2));
        if (o && o->softbody.enabled) {
            o->softbody.pressure = v;
            if (o->softbody.btSoft) o->softbody.btSoft->m_cfg.kPR = v;
        }
        return 0;
    });
    lua_setfield(L, -2, "setPressure");

    lua_pushcfunction(L, [](lua_State* s) -> int {
        LuaEngine* eng = getInstance(s);
        SceneObject* o = (eng && eng->worldRef) ? (lua_isinteger(s, 1) ? eng->worldRef->findById((int)lua_tointeger(s, 1)) : eng->worldRef->findByName(luaL_checkstring(s, 1))) : nullptr;
        float a = std::clamp(static_cast<float>(luaL_checknumber(s, 2)), 0.05f, 1.0f);
        if (o && o->softbody.enabled) o->softbody.opacity = a;
        return 0;
    });
    lua_setfield(L, -2, "setOpacity");

    lua_pushcfunction(L, [](lua_State* s) -> int {
        LuaEngine* eng = getInstance(s);
        SceneObject* o = (eng && eng->worldRef) ? (lua_isinteger(s, 1) ? eng->worldRef->findById((int)lua_tointeger(s, 1)) : eng->worldRef->findByName(luaL_checkstring(s, 1))) : nullptr;
        float vx = static_cast<float>(luaL_checknumber(s, 2));
        float vy = static_cast<float>(luaL_checknumber(s, 3));
        float vz = static_cast<float>(luaL_checknumber(s, 4));
        if (o && o->softbody.enabled && o->softbody.btSoft) {
            o->softbody.btSoft->activate(true);
            o->softbody.btSoft->addVelocity(btVector3(vx, vy, vz));
        }
        return 0;
    });
    lua_setfield(L, -2, "addVelocity");

    lua_pushcfunction(L, [](lua_State* s) -> int {
        LuaEngine* eng = getInstance(s);
        SceneObject* o = (eng && eng->worldRef) ? (lua_isinteger(s, 1) ? eng->worldRef->findById((int)lua_tointeger(s, 1)) : eng->worldRef->findByName(luaL_checkstring(s, 1))) : nullptr;
        if (o && o->softbody.enabled && eng && eng->worldRef) {
            eng->worldRef->rebuildSoftBody(*o);
        }
        return 0;
    });
    lua_setfield(L, -2, "reset");
    lua_setglobal(L, "softbody");

    // audio table
    lua_newtable(L);
    lua_pushcfunction(L, [](lua_State* s) -> int {
        LuaEngine* eng = getInstance(s);
        const char* path = luaL_checkstring(s, 1);
        float vol = static_cast<float>(luaL_optnumber(s, 2, 1.0));
        float pitch = static_cast<float>(luaL_optnumber(s, 3, 1.0));
        bool loop = (lua_toboolean(s, 4) != 0);
        if (eng && eng->audioRef && path) eng->audioRef->playSound2D(eng->assetPath(path), vol, pitch, loop);
        return 0;
    });
    lua_setfield(L, -2, "play2D");

    lua_pushcfunction(L, [](lua_State* s) -> int {
        LuaEngine* eng = getInstance(s);
        const char* path = luaL_checkstring(s, 1);
        float x = static_cast<float>(luaL_checknumber(s, 2));
        float y = static_cast<float>(luaL_checknumber(s, 3));
        float z = static_cast<float>(luaL_checknumber(s, 4));
        float vol = static_cast<float>(luaL_optnumber(s, 5, 1.0));
        float pitch = static_cast<float>(luaL_optnumber(s, 6, 1.0));
        bool loop = (lua_toboolean(s, 7) != 0);
        float minD = static_cast<float>(luaL_optnumber(s, 8, 1.0));
        float maxD = static_cast<float>(luaL_optnumber(s, 9, 35.0));
        if (eng && eng->audioRef && path) {
            eng->audioRef->playSound3D(eng->assetPath(path), glm::vec3(x, y, z), vol, pitch, loop, minD, maxD);
        }
        return 0;
    });
    lua_setfield(L, -2, "play3D");

    lua_pushcfunction(L, [](lua_State* s) -> int {
        LuaEngine* eng = getInstance(s);
        if (eng && eng->audioRef) eng->audioRef->stopAll();
        return 0;
    });
    lua_setfield(L, -2, "stopAll");
    lua_setglobal(L, "audio");

    // light table
    lua_newtable(L);
    lua_pushcfunction(L, [](lua_State* s) -> int {
        LuaEngine* eng = getInstance(s);
        float x = static_cast<float>(luaL_checknumber(s, 1));
        float y = static_cast<float>(luaL_checknumber(s, 2));
        float z = static_cast<float>(luaL_checknumber(s, 3));
        if (eng && eng->worldRef) eng->worldRef->setLightPos(glm::vec3(x, y, z));
        return 0;
    });
    lua_setfield(L, -2, "setPosition");

    lua_pushcfunction(L, [](lua_State* s) -> int {
        LuaEngine* eng = getInstance(s);
        float r = static_cast<float>(luaL_checknumber(s, 1));
        float g = static_cast<float>(luaL_checknumber(s, 2));
        float b = static_cast<float>(luaL_checknumber(s, 3));
        if (eng && eng->worldRef) eng->worldRef->setLightColor(glm::vec3(r, g, b));
        return 0;
    });
    lua_setfield(L, -2, "setColor");

    lua_pushcfunction(L, [](lua_State* s) -> int {
        LuaEngine* eng = getInstance(s);
        float intensity = static_cast<float>(luaL_checknumber(s, 1));
        if (eng && eng->worldRef) eng->worldRef->setLightIntensity(intensity);
        return 0;
    });
    lua_setfield(L, -2, "setIntensity");
    lua_setglobal(L, "light");

    // camera table
    lua_newtable(L);
    lua_pushcfunction(L, [](lua_State* s) -> int {
        LuaEngine* eng = getInstance(s);
        if (eng && eng->cameraRef) {
            lua_pushnumber(s, eng->cameraRef->Position.x);
            lua_pushnumber(s, eng->cameraRef->Position.y);
            lua_pushnumber(s, eng->cameraRef->Position.z);
            return 3;
        }
        lua_pushnumber(s, 0); lua_pushnumber(s, 0); lua_pushnumber(s, 0);
        return 3;
    });
    lua_setfield(L, -2, "getPosition");

    lua_pushcfunction(L, [](lua_State* s) -> int {
        LuaEngine* eng = getInstance(s);
        float x = static_cast<float>(luaL_checknumber(s, 1));
        float y = static_cast<float>(luaL_checknumber(s, 2));
        float z = static_cast<float>(luaL_checknumber(s, 3));
        if (eng && eng->cameraRef) {
            eng->cameraRef->Position = glm::vec3(x, y, z);
        }
        return 0;
    });
    lua_setfield(L, -2, "setPosition");

    lua_pushcfunction(L, [](lua_State* s) -> int {
        LuaEngine* eng = getInstance(s);
        if (eng && eng->cameraRef) {
            lua_pushnumber(s, eng->cameraRef->Front.x);
            lua_pushnumber(s, eng->cameraRef->Front.y);
            lua_pushnumber(s, eng->cameraRef->Front.z);
            return 3;
        }
        lua_pushnumber(s, 0); lua_pushnumber(s, 0); lua_pushnumber(s, -1);
        return 3;
    });
    lua_setfield(L, -2, "getForward");

    lua_pushcfunction(L, [](lua_State* s) -> int {
        LuaEngine* eng = getInstance(s);
        float yaw = static_cast<float>(luaL_checknumber(s, 1));
        float pitch = std::clamp(static_cast<float>(luaL_checknumber(s, 2)), -89.0f, 89.0f);
        if (eng && eng->cameraRef) {
            eng->cameraRef->Yaw = yaw;
            eng->cameraRef->Pitch = pitch;
            glm::vec3 f;
            f.x = std::cos(glm::radians(yaw)) * std::cos(glm::radians(pitch));
            f.y = std::sin(glm::radians(pitch));
            f.z = std::sin(glm::radians(yaw)) * std::cos(glm::radians(pitch));
            eng->cameraRef->Front = glm::normalize(f);
            eng->cameraRef->Right = glm::normalize(glm::cross(eng->cameraRef->Front, eng->cameraRef->WorldUp));
            eng->cameraRef->Up = glm::normalize(glm::cross(eng->cameraRef->Right, eng->cameraRef->Front));
        }
        return 0;
    });
    lua_setfield(L, -2, "setRotation");

    lua_pushcfunction(L, [](lua_State* s) -> int {
        LuaEngine* eng = getInstance(s);
        float tx = static_cast<float>(luaL_checknumber(s, 1));
        float ty = static_cast<float>(luaL_checknumber(s, 2));
        float tz = static_cast<float>(luaL_checknumber(s, 3));
        if (eng && eng->cameraRef) {
            glm::vec3 dir = glm::vec3(tx, ty, tz) - eng->cameraRef->Position;
            if (glm::length(dir) > 0.0001f) {
                dir = glm::normalize(dir);
                eng->cameraRef->Front = dir;
                eng->cameraRef->Pitch = glm::degrees(std::asin(std::clamp(dir.y, -0.999f, 0.999f)));
                eng->cameraRef->Yaw = glm::degrees(std::atan2(dir.z, dir.x));
                eng->cameraRef->Right = glm::normalize(glm::cross(dir, eng->cameraRef->WorldUp));
                eng->cameraRef->Up = glm::normalize(glm::cross(eng->cameraRef->Right, dir));
            }
        }
        return 0;
    });
    lua_setfield(L, -2, "lookAt");

    lua_pushcfunction(L, [](lua_State* s) -> int {
        LuaEngine* eng = getInstance(s);
        float fov = static_cast<float>(luaL_checknumber(s, 1));
        if (eng) {
            if (eng->cameraRef) eng->cameraRef->Zoom = std::clamp(fov, 10.0f, 150.0f);
            if (auto* cam = findActiveCameraObject(eng->worldRef)) {
                cam->camera.fov = std::clamp(fov, 10.0f, 150.0f);
            }
        }
        return 0;
    });
    lua_setfield(L, -2, "setFov");

    lua_pushcfunction(L, [](lua_State* s) -> int {
        LuaEngine* eng = getInstance(s);
        float fov = (eng && eng->cameraRef) ? eng->cameraRef->Zoom : 60.0f;
        if (auto* cam = findActiveCameraObject(eng ? eng->worldRef : nullptr)) fov = cam->camera.fov;
        lua_pushnumber(s, fov);
        return 1;
    });
    lua_setfield(L, -2, "getFov");

    lua_pushcfunction(L, [](lua_State* s) -> int {
        LuaEngine* eng = getInstance(s);
        float roll = static_cast<float>(luaL_checknumber(s, 1));
        if (auto* cam = findActiveCameraObject(eng ? eng->worldRef : nullptr)) {
            cam->camera.roll = roll;
        }
        return 0;
    });
    lua_setfield(L, -2, "setRoll");

    lua_pushcfunction(L, [](lua_State* s) -> int {
        LuaEngine* eng = getInstance(s);
        float roll = 0.0f;
        if (auto* cam = findActiveCameraObject(eng ? eng->worldRef : nullptr)) roll = cam->camera.roll;
        lua_pushnumber(s, roll);
        return 1;
    });
    lua_setfield(L, -2, "getRoll");

    lua_pushcfunction(L, [](lua_State* s) -> int {
        LuaEngine* eng = getInstance(s);
        float n = static_cast<float>(luaL_checknumber(s, 1));
        float f = static_cast<float>(luaL_checknumber(s, 2));
        if (auto* cam = findActiveCameraObject(eng ? eng->worldRef : nullptr)) {
            cam->camera.nearPlane = std::max(0.01f, n);
            cam->camera.farPlane = std::max(n + 1.0f, f);
        }
        return 0;
    });
    lua_setfield(L, -2, "setNearFar");

    lua_pushcfunction(L, [](lua_State* s) -> int {
        LuaEngine* eng = getInstance(s);
        float intensity = static_cast<float>(luaL_checknumber(s, 1));
        float decay = static_cast<float>(luaL_optnumber(s, 2, 3.0));
        if (auto* cam = findActiveCameraObject(eng ? eng->worldRef : nullptr)) {
            cam->camera.shakeIntensity = std::max(0.0f, intensity);
            cam->camera.shakeDecay = std::max(0.1f, decay);
        }
        return 0;
    });
    lua_setfield(L, -2, "shake");

    lua_pushcfunction(L, [](lua_State* s) -> int {
        LuaEngine* eng = getInstance(s);
        const char* name = luaL_checkstring(s, 1);
        float intensity = static_cast<float>(luaL_optnumber(s, 2, 0.4));
        float param1 = static_cast<float>(luaL_optnumber(s, 3, 1.0));
        float param2 = static_cast<float>(luaL_optnumber(s, 4, 1.0));
        CameraEffectType t;
        if (eng && parseEffectTypeStr(name, t)) {
            if (auto* cam = findActiveCameraObject(eng->worldRef)) {
                for (auto& fx : cam->camera.effects) {
                    if (fx.type == t) {
                        fx.enabled = true;
                        fx.intensity = intensity;
                        if (lua_gettop(s) >= 3) fx.param1 = param1;
                        if (lua_gettop(s) >= 4) fx.param2 = param2;
                        return 0;
                    }
                }
                CameraEffect fx;
                fx.type = t;
                fx.enabled = true;
                fx.intensity = intensity;
                fx.param1 = param1;
                fx.param2 = param2;
                cam->camera.effects.push_back(fx);
            }
        }
        return 0;
    });
    lua_setfield(L, -2, "addEffect");

    lua_pushcfunction(L, [](lua_State* s) -> int {
        LuaEngine* eng = getInstance(s);
        const char* name = luaL_checkstring(s, 1);
        float intensity = static_cast<float>(luaL_checknumber(s, 2));
        bool enabled = (lua_gettop(s) >= 3) ? (lua_toboolean(s, 3) != 0) : true;
        CameraEffectType t;
        if (eng && parseEffectTypeStr(name, t)) {
            if (auto* cam = findActiveCameraObject(eng->worldRef)) {
                for (auto& fx : cam->camera.effects) {
                    if (fx.type == t) {
                        fx.intensity = intensity;
                        fx.enabled = enabled;
                        return 0;
                    }
                }
                CameraEffect fx;
                fx.type = t;
                fx.intensity = intensity;
                fx.enabled = enabled;
                cam->camera.effects.push_back(fx);
            }
        }
        return 0;
    });
    lua_setfield(L, -2, "setEffect");

    lua_pushcfunction(L, [](lua_State* s) -> int {
        LuaEngine* eng = getInstance(s);
        if (auto* cam = findActiveCameraObject(eng ? eng->worldRef : nullptr)) {
            cam->camera.effects.clear();
        }
        return 0;
    });
    lua_setfield(L, -2, "clearEffects");

    lua_pushcfunction(L, [](lua_State* s) -> int {
        LuaEngine* eng = getInstance(s);
        float yaw = (eng && eng->cameraRef) ? eng->cameraRef->Yaw : 0.0f;
        float pitch = (eng && eng->cameraRef) ? eng->cameraRef->Pitch : 0.0f;
        lua_pushnumber(s, yaw);
        lua_pushnumber(s, pitch);
        return 2;
    });
    lua_setfield(L, -2, "getRotation");

    lua_pushcfunction(L, [](lua_State* s) -> int {
        const auto* eng=getInstance(s);
        for(auto v:{eng->viewOrigin,eng->viewDirection}){
            lua_pushnumber(s,v.x);lua_pushnumber(s,v.y);lua_pushnumber(s,v.z);
        }
        return 6;
    });
    lua_setfield(L,-2,"getViewRay");

    lua_pushcfunction(L, [](lua_State* s) -> int {
        auto* eng=getInstance(s);
        if(eng->renderRef)eng->renderRef->getSettings().flashlight=lua_toboolean(s,1)!=0;
        return 0;
    });
    lua_setfield(L,-2,"setFlashlight");

    lua_pushcfunction(L, [](lua_State* s) -> int {
        auto* eng=getInstance(s);
        auto* env=eng->renderRef?eng->renderRef->getEnvironment():nullptr;
        if(!env || !env->viewRig())return luaL_error(s,"This scene needs Range.frig and Armory.frig");
        auto& rig=*env->viewRig();
        if(lua_isnoneornil(s,1)){rig.hide();return 0;}
        luaL_checktype(s,1,LUA_TTABLE);
        auto field=[&](const char* key,float fallback=0.f){
            lua_getfield(s,1,key);
            float value=static_cast<float>(luaL_optnumber(s,-1,fallback));
            lua_pop(s,1);
            if(!std::isfinite(value))luaL_error(s,"Invalid view model field %s",key);
            return value;
        };
        lua_getfield(s,1,"model");
        const auto model=luaL_checkinteger(s,-1);
        if(model<1 || model>4)return luaL_error(s,"Expected view model 1..4");
        lua_pop(s,1);
        ViewRig::Pose pose;
        pose.model=static_cast<int>(model-1);
        pose.offset=glm::vec3(field("x"),field("y"),field("z"));
        pose.degrees=glm::vec3(field("pitch"),field("yaw"),field("roll"));
        pose.aim=field("aim");
        pose.trigger=field("trigger");
        pose.pump=field("pump");
        pose.slide=field("slide");
        pose.flash=field("flash");
        pose.reach=field("reach");
        pose.inspect=field("inspect",-1);
        pose.reload=field("reload",-1);
        pose.feed=field("feed");
        pose.drift=field("drift");
        lua_getfield(s,1,"dry");
        pose.dry=lua_toboolean(s,-1)!=0;
        rig.pose=pose;
        rig.visible=true;
        return 0;
    });
    lua_setfield(L,-2,"setViewModel");
    lua_setglobal(L, "camera");

    // render table (Post-processing & Bodycam effects)
    lua_newtable(L);
    lua_pushcfunction(L, [](lua_State* s) -> int {
        LuaEngine* eng = getInstance(s);
        float val = static_cast<float>(luaL_checknumber(s, 1));
        if (eng && eng->renderRef) eng->renderRef->getSettings().fisheye = std::clamp(val, 0.0f, 1.0f);
        return 0;
    });
    lua_setfield(L, -2, "setFisheye");

    lua_pushcfunction(L, [](lua_State* s) -> int {
        LuaEngine* eng = getInstance(s);
        float val = (eng && eng->renderRef) ? eng->renderRef->getSettings().fisheye : 0.0f;
        lua_pushnumber(s, val);
        return 1;
    });
    lua_setfield(L, -2, "getFisheye");

    lua_pushcfunction(L, [](lua_State* s) -> int {
        LuaEngine* eng = getInstance(s);
        float val = static_cast<float>(luaL_checknumber(s, 1));
        if (eng && eng->renderRef) eng->renderRef->getSettings().chromaticAberration = std::clamp(val, 0.0f, 0.1f);
        return 0;
    });
    lua_setfield(L, -2, "setChromaticAberration");

    lua_pushcfunction(L, [](lua_State* s) -> int {
        LuaEngine* eng = getInstance(s);
        float val = (eng && eng->renderRef) ? eng->renderRef->getSettings().chromaticAberration : 0.0f;
        lua_pushnumber(s, val);
        return 1;
    });
    lua_setfield(L, -2, "getChromaticAberration");

    lua_pushcfunction(L, [](lua_State* s) -> int {
        LuaEngine* eng = getInstance(s);
        float val = static_cast<float>(luaL_checknumber(s, 1));
        if (eng && eng->renderRef) eng->renderRef->getSettings().vignetteStrength = std::clamp(val, 0.0f, 1.0f);
        return 0;
    });
    lua_setfield(L, -2, "setVignette");

    lua_pushcfunction(L, [](lua_State* s) -> int {
        LuaEngine* eng = getInstance(s);
        float val = (eng && eng->renderRef) ? eng->renderRef->getSettings().vignetteStrength : 0.0f;
        lua_pushnumber(s, val);
        return 1;
    });
    lua_setfield(L, -2, "getVignette");

    lua_pushcfunction(L, [](lua_State* s) -> int {
        LuaEngine* eng = getInstance(s);
        float val = static_cast<float>(luaL_checknumber(s, 1));
        if (eng && eng->renderRef) eng->renderRef->getSettings().filmGrain = std::clamp(val, 0.0f, 2.0f);
        return 0;
    });
    lua_setfield(L, -2, "setFilmGrain");

    lua_pushcfunction(L, [](lua_State* s) -> int {
        LuaEngine* eng = getInstance(s);
        float val = (eng && eng->renderRef) ? eng->renderRef->getSettings().filmGrain : 0.0f;
        lua_pushnumber(s, val);
        return 1;
    });
    lua_setfield(L, -2, "getFilmGrain");

    lua_pushcfunction(L, [](lua_State* s) -> int {
        LuaEngine* eng = getInstance(s);
        float val = static_cast<float>(luaL_checknumber(s, 1));
        if (eng && eng->renderRef) eng->renderRef->getSettings().exposure = std::clamp(val, 0.1f, 5.0f);
        return 0;
    });
    lua_setfield(L, -2, "setExposure");

    lua_pushcfunction(L, [](lua_State* s) -> int {
        LuaEngine* eng = getInstance(s);
        float val = (eng && eng->renderRef) ? eng->renderRef->getSettings().exposure : 1.0f;
        lua_pushnumber(s, val);
        return 1;
    });
    lua_setfield(L, -2, "getExposure");
    lua_setglobal(L, "render");

    // input table
    lua_newtable(L);
    lua_pushcfunction(L, [](lua_State* s) -> int {
        LuaEngine* eng = getInstance(s);
        const char* k = luaL_checkstring(s, 1);
        bool down = false;
        if (eng && eng->windowRef && k) {
            std::string key(k);
            int code = -1;
            if (key.size() == 1 && key[0] >= 'A' && key[0] <= 'Z') code = GLFW_KEY_A + (key[0] - 'A');
            else if (key.size() == 1 && key[0] >= '0' && key[0] <= '9') code = GLFW_KEY_0 + (key[0] - '0');
            else if (key == "SPACE") code = GLFW_KEY_SPACE;
            else if (key == "SHIFT") code = GLFW_KEY_LEFT_SHIFT;
            else if (key == "CTRL") code = GLFW_KEY_LEFT_CONTROL;
            else if (key == "ALT") code = GLFW_KEY_LEFT_ALT;
            else if (key == "TAB") code = GLFW_KEY_TAB;
            else if (key == "ENTER") code = GLFW_KEY_ENTER;
            else if (key == "ESC") code = GLFW_KEY_ESCAPE;
            else if (key == "UP") code = GLFW_KEY_UP;
            else if (key == "DOWN") code = GLFW_KEY_DOWN;
            else if (key == "LEFT") code = GLFW_KEY_LEFT;
            else if (key == "RIGHT") code = GLFW_KEY_RIGHT;
            if (code != -1) down = (glfwGetKey(eng->windowRef, code) == GLFW_PRESS);
        }
        lua_pushboolean(s, down);
        return 1;
    });
    lua_setfield(L, -2, "isKeyDown");

    lua_pushcfunction(L, [](lua_State* s) -> int {
        LuaEngine* eng = getInstance(s);
        int btn = static_cast<int>(luaL_optinteger(s, 1, 0));
        bool down = false;
        if (eng && eng->windowRef) {
            int gbtn = (btn == 1) ? GLFW_MOUSE_BUTTON_RIGHT : ((btn == 2) ? GLFW_MOUSE_BUTTON_MIDDLE : GLFW_MOUSE_BUTTON_LEFT);
            down = (glfwGetMouseButton(eng->windowRef, gbtn) == GLFW_PRESS);
        }
        lua_pushboolean(s, down);
        return 1;
    });
    lua_setfield(L, -2, "isMouseDown");

    auto getMDelta = [](lua_State* s) -> int {
        LuaEngine* eng = getInstance(s);
        float mx = 0.0f, my = 0.0f;
        if (eng) {
            mx = eng->mouseDeltaX;
            my = eng->mouseDeltaY;
            eng->mouseDeltaX = 0.0f;
            eng->mouseDeltaY = 0.0f;
        }
        lua_pushnumber(s, mx);
        lua_pushnumber(s, my);
        return 2;
    };
    lua_pushcfunction(L, getMDelta);
    lua_setfield(L, -2, "getMouseDelta");

    lua_pushcfunction(L, [](lua_State* s) -> int {
        LuaEngine* eng = getInstance(s);
        bool lock = (lua_toboolean(s, 1) != 0);
        if (eng) eng->pendingCursorLock = lock ? 1 : 0;
        return 0;
    });
    lua_setfield(L, -2, "setCursorLocked");

    lua_pushcfunction(L, [](lua_State* s) -> int {
        LuaEngine* eng = getInstance(s);
        lua_pushboolean(s, eng ? eng->currentCursorLocked : false);
        return 1;
    });
    lua_setfield(L, -2, "isCursorLocked");
    lua_setglobal(L, "input");

    // ui table (Custom OpenGL In-Game UI System - NOT ImGui)
    lua_newtable(L);

    lua_pushcfunction(L, [](lua_State* s) -> int {
        LuaEngine* eng = getInstance(s);
        const char* txt = luaL_optstring(s, 1, "Text");
        float x = static_cast<float>(luaL_optnumber(s, 2, 24.0));
        float y = static_cast<float>(luaL_optnumber(s, 3, 24.0));
        float fontSize = static_cast<float>(luaL_optnumber(s, 4, 24.0));
        float r = static_cast<float>(luaL_optnumber(s, 5, 1.0));
        float g = static_cast<float>(luaL_optnumber(s, 6, 1.0));
        float b = static_cast<float>(luaL_optnumber(s, 7, 1.0));
        float a = static_cast<float>(luaL_optnumber(s, 8, 1.0));
        int id = 0;
        if (eng && eng->uiRef) {
            UIElementComponent c;
            c.enabled = true;
            c.type = UIElementType::Text;
            c.textAlign = UITextAlign::Left;
            c.text = txt ? txt : "";
            c.pos = glm::vec2(x, y);
            c.size = glm::vec2(0.0f, 0.0f);
            c.fontSize = fontSize;
            c.textColor = glm::vec4(r, g, b, a);
            id = eng->uiRef->createRuntimeElement("UIText", c);
        }
        lua_pushinteger(s, id);
        return 1;
    });
    lua_setfield(L, -2, "createText");

    lua_pushcfunction(L, [](lua_State* s) -> int {
        LuaEngine* eng = getInstance(s);
        float x = static_cast<float>(luaL_optnumber(s, 1, 20.0));
        float y = static_cast<float>(luaL_optnumber(s, 2, 20.0));
        float w = static_cast<float>(luaL_optnumber(s, 3, 220.0));
        float h = static_cast<float>(luaL_optnumber(s, 4, 120.0));
        float r = static_cast<float>(luaL_optnumber(s, 5, 0.1));
        float g = static_cast<float>(luaL_optnumber(s, 6, 0.12));
        float b = static_cast<float>(luaL_optnumber(s, 7, 0.16));
        float a = static_cast<float>(luaL_optnumber(s, 8, 0.8));
        int id = 0;
        if (eng && eng->uiRef) {
            UIElementComponent c;
            c.enabled = true;
            c.type = UIElementType::Panel;
            c.pos = glm::vec2(x, y);
            c.size = glm::vec2(w, h);
            c.bgColor = glm::vec4(r, g, b, a);
            id = eng->uiRef->createRuntimeElement("UIPanel", c);
        }
        lua_pushinteger(s, id);
        return 1;
    });
    lua_setfield(L, -2, "createPanel");

    lua_pushcfunction(L, [](lua_State* s) -> int {
        LuaEngine* eng = getInstance(s);
        const char* txt = luaL_optstring(s, 1, "Button");
        float x = static_cast<float>(luaL_optnumber(s, 2, 20.0));
        float y = static_cast<float>(luaL_optnumber(s, 3, 20.0));
        float w = static_cast<float>(luaL_optnumber(s, 4, 180.0));
        float h = static_cast<float>(luaL_optnumber(s, 5, 44.0));
        int id = 0;
        if (eng && eng->uiRef) {
            UIElementComponent c;
            c.enabled = true;
            c.type = UIElementType::Button;
            c.textAlign = UITextAlign::Center;
            c.text = txt ? txt : "";
            c.pos = glm::vec2(x, y);
            c.size = glm::vec2(w, h);
            c.fontSize = 20.0f;
            id = eng->uiRef->createRuntimeElement("UIButton", c);
            if (lua_gettop(s) >= 6 && lua_isfunction(s, 6)) {
                lua_pushvalue(s, 6);
                eng->uiClickCallbacks[id] = luaL_ref(s, LUA_REGISTRYINDEX);
            }
        }
        lua_pushinteger(s, id);
        return 1;
    });
    lua_setfield(L, -2, "createButton");

    lua_pushcfunction(L, [](lua_State* s) -> int {
        LuaEngine* eng = getInstance(s);
        float x = static_cast<float>(luaL_optnumber(s, 1, 20.0));
        float y = static_cast<float>(luaL_optnumber(s, 2, 20.0));
        float w = static_cast<float>(luaL_optnumber(s, 3, 220.0));
        float h = static_cast<float>(luaL_optnumber(s, 4, 24.0));
        float val = static_cast<float>(luaL_optnumber(s, 5, 1.0));
        float r = static_cast<float>(luaL_optnumber(s, 6, 0.24));
        float g = static_cast<float>(luaL_optnumber(s, 7, 0.68));
        float b = static_cast<float>(luaL_optnumber(s, 8, 0.96));
        int id = 0;
        if (eng && eng->uiRef) {
            UIElementComponent c;
            c.enabled = true;
            c.type = UIElementType::ProgressBar;
            c.pos = glm::vec2(x, y);
            c.size = glm::vec2(w, h);
            c.value = std::clamp(val, 0.0f, 1.0f);
            c.text.clear();
            c.fillColor = glm::vec4(r, g, b, 0.95f);
            id = eng->uiRef->createRuntimeElement("UIBar", c);
        }
        lua_pushinteger(s, id);
        return 1;
    });
    lua_setfield(L, -2, "createBar");

    lua_pushcfunction(L, [](lua_State* s) -> int {
        LuaEngine* eng = getInstance(s);
        const char* tex = luaL_optstring(s, 1, "");
        float x = static_cast<float>(luaL_optnumber(s, 2, 20.0));
        float y = static_cast<float>(luaL_optnumber(s, 3, 20.0));
        float w = static_cast<float>(luaL_optnumber(s, 4, 96.0));
        float h = static_cast<float>(luaL_optnumber(s, 5, 96.0));
        int id = 0;
        if (eng && eng->uiRef) {
            UIElementComponent c;
            c.enabled = true;
            c.type = UIElementType::Image;
            c.texturePath = tex ? tex : "";
            c.pos = glm::vec2(x, y);
            c.size = glm::vec2(w, h);
            c.borderWidth = 0.0f;
            id = eng->uiRef->createRuntimeElement("UIImage", c);
        }
        lua_pushinteger(s, id);
        return 1;
    });
    lua_setfield(L, -2, "createImage");

    lua_pushcfunction(L, [](lua_State* s) -> int {
        LuaEngine* eng = getInstance(s);
        const char* name = luaL_checkstring(s, 1);
        int id = (eng && eng->uiRef) ? eng->uiRef->findAnyByName(eng->worldRef, name ? name : "") : 0;
        lua_pushinteger(s, id);
        return 1;
    });
    lua_setfield(L, -2, "find");

    lua_pushcfunction(L, [](lua_State* s) -> int {
        LuaEngine* eng = getInstance(s);
        int id = static_cast<int>(luaL_checkinteger(s, 1));
        const char* txt = luaL_checkstring(s, 2);
        if (eng && eng->uiRef) {
            if (auto* c = eng->uiRef->resolveElement(eng->worldRef, id)) c->text = txt ? txt : "";
        }
        return 0;
    });
    lua_setfield(L, -2, "setText");

    lua_pushcfunction(L, [](lua_State* s) -> int {
        LuaEngine* eng = getInstance(s);
        int id = static_cast<int>(luaL_checkinteger(s, 1));
        std::string txt;
        if (eng && eng->uiRef) {
            if (auto* c = eng->uiRef->resolveElement(eng->worldRef, id)) txt = c->text;
        }
        lua_pushstring(s, txt.c_str());
        return 1;
    });
    lua_setfield(L, -2, "getText");

    lua_pushcfunction(L, [](lua_State* s) -> int {
        LuaEngine* eng = getInstance(s);
        int id = static_cast<int>(luaL_checkinteger(s, 1));
        float x = static_cast<float>(luaL_checknumber(s, 2));
        float y = static_cast<float>(luaL_checknumber(s, 3));
        if (eng && eng->uiRef) {
            if (auto* c = eng->uiRef->resolveElement(eng->worldRef, id)) c->pos = glm::vec2(x, y);
        }
        return 0;
    });
    lua_setfield(L, -2, "setPosition");

    lua_pushcfunction(L, [](lua_State* s) -> int {
        LuaEngine* eng = getInstance(s);
        int id = static_cast<int>(luaL_checkinteger(s, 1));
        float w = static_cast<float>(luaL_checknumber(s, 2));
        float h = static_cast<float>(luaL_checknumber(s, 3));
        if (eng && eng->uiRef) {
            if (auto* c = eng->uiRef->resolveElement(eng->worldRef, id)) c->size = glm::vec2(w, h);
        }
        return 0;
    });
    lua_setfield(L, -2, "setSize");

    lua_pushcfunction(L, [](lua_State* s) -> int {
        LuaEngine* eng = getInstance(s);
        int id = static_cast<int>(luaL_checkinteger(s, 1));
        const char* anch = luaL_checkstring(s, 2);
        if (eng && eng->uiRef) {
            if (auto* c = eng->uiRef->resolveElement(eng->worldRef, id)) c->anchor = parseAnchorStr(anch);
        }
        return 0;
    });
    lua_setfield(L, -2, "setAnchor");

    lua_pushcfunction(L, [](lua_State* s) -> int {
        LuaEngine* eng = getInstance(s);
        int id = static_cast<int>(luaL_checkinteger(s, 1));
        const char* al = luaL_checkstring(s, 2);
        if (eng && eng->uiRef) {
            if (auto* c = eng->uiRef->resolveElement(eng->worldRef, id)) c->textAlign = parseAlignStr(al);
        }
        return 0;
    });
    lua_setfield(L, -2, "setAlign");

    lua_pushcfunction(L, [](lua_State* s) -> int {
        LuaEngine* eng = getInstance(s);
        int id = static_cast<int>(luaL_checkinteger(s, 1));
        float r = static_cast<float>(luaL_checknumber(s, 2));
        float g = static_cast<float>(luaL_checknumber(s, 3));
        float b = static_cast<float>(luaL_checknumber(s, 4));
        float a = static_cast<float>(luaL_optnumber(s, 5, 1.0));
        if (eng && eng->uiRef) {
            if (auto* c = eng->uiRef->resolveElement(eng->worldRef, id)) {
                if (c->type == UIElementType::Text || c->type == UIElementType::Image) {
                    c->textColor = glm::vec4(r, g, b, a);
                } else {
                    c->bgColor = glm::vec4(r, g, b, a);
                }
            }
        }
        return 0;
    });
    lua_setfield(L, -2, "setColor");

    lua_pushcfunction(L, [](lua_State* s) -> int {
        LuaEngine* eng = getInstance(s);
        int id = static_cast<int>(luaL_checkinteger(s, 1));
        float r = static_cast<float>(luaL_checknumber(s, 2));
        float g = static_cast<float>(luaL_checknumber(s, 3));
        float b = static_cast<float>(luaL_checknumber(s, 4));
        float a = static_cast<float>(luaL_optnumber(s, 5, 1.0));
        if (eng && eng->uiRef) {
            if (auto* c = eng->uiRef->resolveElement(eng->worldRef, id)) {
                c->fillColor = glm::vec4(r, g, b, a);
            }
        }
        return 0;
    });
    lua_setfield(L, -2, "setFillColor");

    lua_pushcfunction(L, [](lua_State* s) -> int {
        LuaEngine* eng = getInstance(s);
        int id = static_cast<int>(luaL_checkinteger(s, 1));
        float w = static_cast<float>(luaL_checknumber(s, 2));
        float r = static_cast<float>(luaL_optnumber(s, 3, 1.0));
        float g = static_cast<float>(luaL_optnumber(s, 4, 1.0));
        float b = static_cast<float>(luaL_optnumber(s, 5, 1.0));
        float a = static_cast<float>(luaL_optnumber(s, 6, 0.5));
        if (eng && eng->uiRef) {
            if (auto* c = eng->uiRef->resolveElement(eng->worldRef, id)) {
                c->borderWidth = std::max(0.0f, w);
                c->borderColor = glm::vec4(r, g, b, a);
            }
        }
        return 0;
    });
    lua_setfield(L, -2, "setBorder");

    lua_pushcfunction(L, [](lua_State* s) -> int {
        LuaEngine* eng = getInstance(s);
        int id = static_cast<int>(luaL_checkinteger(s, 1));
        float rad = static_cast<float>(luaL_checknumber(s, 2));
        if (eng && eng->uiRef) {
            if (auto* c = eng->uiRef->resolveElement(eng->worldRef, id)) c->cornerRadius = std::max(0.0f, rad);
        }
        return 0;
    });
    lua_setfield(L, -2, "setCornerRadius");

    lua_pushcfunction(L, [](lua_State* s) -> int {
        LuaEngine* eng = getInstance(s);
        int id = static_cast<int>(luaL_checkinteger(s, 1));
        float sz = static_cast<float>(luaL_checknumber(s, 2));
        if (eng && eng->uiRef) {
            if (auto* c = eng->uiRef->resolveElement(eng->worldRef, id)) c->fontSize = std::clamp(sz, 6.0f, 160.0f);
        }
        return 0;
    });
    lua_setfield(L, -2, "setFontSize");

    lua_pushcfunction(L, [](lua_State* s) -> int {
        LuaEngine* eng = getInstance(s);
        int id = static_cast<int>(luaL_checkinteger(s, 1));
        float val = static_cast<float>(luaL_checknumber(s, 2));
        if (eng && eng->uiRef) {
            if (auto* c = eng->uiRef->resolveElement(eng->worldRef, id)) c->value = std::clamp(val, 0.0f, 1.0f);
        }
        return 0;
    });
    lua_setfield(L, -2, "setValue");

    lua_pushcfunction(L, [](lua_State* s) -> int {
        LuaEngine* eng = getInstance(s);
        int id = static_cast<int>(luaL_checkinteger(s, 1));
        const char* tex = luaL_checkstring(s, 2);
        if (eng && eng->uiRef) {
            if (auto* c = eng->uiRef->resolveElement(eng->worldRef, id)) c->texturePath = tex ? tex : "";
        }
        return 0;
    });
    lua_setfield(L, -2, "setTexture");

    lua_pushcfunction(L, [](lua_State* s) -> int {
        LuaEngine* eng = getInstance(s);
        int id = static_cast<int>(luaL_checkinteger(s, 1));
        bool vis = (lua_toboolean(s, 2) != 0);
        if (eng && eng->uiRef) {
            if (auto* c = eng->uiRef->resolveElement(eng->worldRef, id)) c->visible = vis;
        }
        return 0;
    });
    lua_setfield(L, -2, "setVisible");

    lua_pushcfunction(L, [](lua_State* s) -> int {
        LuaEngine* eng = getInstance(s);
        int id = static_cast<int>(luaL_checkinteger(s, 1));
        int z = static_cast<int>(luaL_checkinteger(s, 2));
        if (eng && eng->uiRef) {
            if (auto* c = eng->uiRef->resolveElement(eng->worldRef, id)) c->zOrder = z;
        }
        return 0;
    });
    lua_setfield(L, -2, "setZOrder");

    lua_pushcfunction(L, [](lua_State* s) -> int {
        LuaEngine* eng = getInstance(s);
        int id = static_cast<int>(luaL_checkinteger(s, 1));
        if (eng && lua_isfunction(s, 2)) {
            auto it = eng->uiClickCallbacks.find(id);
            if (it != eng->uiClickCallbacks.end() && it->second != -1) {
                luaL_unref(s, LUA_REGISTRYINDEX, it->second);
            }
            lua_pushvalue(s, 2);
            eng->uiClickCallbacks[id] = luaL_ref(s, LUA_REGISTRYINDEX);
        }
        return 0;
    });
    lua_setfield(L, -2, "setOnClick");

    lua_pushcfunction(L, [](lua_State* s) -> int {
        LuaEngine* eng = getInstance(s);
        int id = static_cast<int>(luaL_checkinteger(s, 1));
        bool res = false;
        if (eng && eng->uiRef) {
            if (auto* c = eng->uiRef->resolveElement(eng->worldRef, id)) res = c->clicked;
        }
        lua_pushboolean(s, res);
        return 1;
    });
    lua_setfield(L, -2, "isClicked");

    lua_pushcfunction(L, [](lua_State* s) -> int {
        LuaEngine* eng = getInstance(s);
        int id = static_cast<int>(luaL_checkinteger(s, 1));
        bool res = false;
        if (eng && eng->uiRef) {
            if (auto* c = eng->uiRef->resolveElement(eng->worldRef, id)) res = c->hovered;
        }
        lua_pushboolean(s, res);
        return 1;
    });
    lua_setfield(L, -2, "isHovered");

    lua_pushcfunction(L, [](lua_State* s) -> int {
        LuaEngine* eng = getInstance(s);
        int id = static_cast<int>(luaL_checkinteger(s, 1));
        if (eng && eng->uiRef) {
            eng->uiRef->removeRuntimeById(id);
            auto it = eng->uiClickCallbacks.find(id);
            if (it != eng->uiClickCallbacks.end()) {
                if (it->second != -1) luaL_unref(s, LUA_REGISTRYINDEX, it->second);
                eng->uiClickCallbacks.erase(it);
            }
        }
        return 0;
    });
    lua_setfield(L, -2, "remove");

    lua_pushcfunction(L, [](lua_State* s) -> int {
        LuaEngine* eng = getInstance(s);
        if (eng) {
            if (eng->uiRef) eng->uiRef->clearRuntime();
            for (auto& kv : eng->uiClickCallbacks) {
                if (kv.second != -1) luaL_unref(s, LUA_REGISTRYINDEX, kv.second);
            }
            eng->uiClickCallbacks.clear();
        }
        return 0;
    });
    lua_setfield(L, -2, "clear");

    lua_pushcfunction(L, [](lua_State* s) -> int {
        LuaEngine* eng = getInstance(s);
        int w = (eng && eng->uiRef) ? eng->uiRef->getViewportWidth() : 1280;
        int h = (eng && eng->uiRef) ? eng->uiRef->getViewportHeight() : 720;
        lua_pushinteger(s, w);
        lua_pushinteger(s, h);
        return 2;
    });
    lua_setfield(L, -2, "getScreenSize");

    lua_setglobal(L, "ui");
}

void LuaEngine::pushSelfTable(int objectId, const std::string& name) {
    lua_newtable(L);
    lua_pushinteger(L, objectId);
    lua_setfield(L, -2, "id");
    lua_pushstring(L, name.c_str());
    lua_setfield(L, -2, "name");

    auto getArgOffset = [](lua_State* s) -> int {
        return lua_istable(s, 1) ? 1 : 0;
    };

    lua_pushinteger(L, objectId);
    lua_pushcclosure(L, [](lua_State* s) -> int {
        LuaEngine* eng = getInstance(s);
        int id = static_cast<int>(lua_tointeger(s, lua_upvalueindex(1)));
        int off = lua_istable(s, 1) ? 1 : 0;
        float x = static_cast<float>(luaL_checknumber(s, 1 + off));
        float y = static_cast<float>(luaL_checknumber(s, 2 + off));
        float z = static_cast<float>(luaL_checknumber(s, 3 + off));
        if (eng && eng->worldRef) {
            if (auto* o = eng->worldRef->findById(id)) eng->worldRef->setObjectPosition(o, glm::vec3(x, y, z));
        }
        return 0;
    }, 1);
    lua_setfield(L, -2, "setPosition");

    lua_pushinteger(L, objectId);
    lua_pushcclosure(L, [](lua_State* s) -> int {
        LuaEngine* eng = getInstance(s);
        int id = static_cast<int>(lua_tointeger(s, lua_upvalueindex(1)));
        int off = lua_istable(s, 1) ? 1 : 0;
        float dx = static_cast<float>(luaL_checknumber(s, 1 + off));
        float dy = static_cast<float>(luaL_checknumber(s, 2 + off));
        float dz = static_cast<float>(luaL_checknumber(s, 3 + off));
        if (eng && eng->worldRef) {
            if (auto* o = eng->worldRef->findById(id)) {
                eng->worldRef->setObjectPosition(o, o->position + glm::vec3(dx, dy, dz));
            }
        }
        return 0;
    }, 1);
    lua_setfield(L, -2, "move");

    lua_pushinteger(L, objectId);
    lua_pushcclosure(L, [](lua_State* s) -> int {
        LuaEngine* eng = getInstance(s);
        int id = static_cast<int>(lua_tointeger(s, lua_upvalueindex(1)));
        if (eng && eng->worldRef) {
            if (auto* o = eng->worldRef->findById(id)) {
                lua_pushnumber(s, o->position.x);
                lua_pushnumber(s, o->position.y);
                lua_pushnumber(s, o->position.z);
                return 3;
            }
        }
        lua_pushnumber(s, 0); lua_pushnumber(s, 0); lua_pushnumber(s, 0);
        return 3;
    }, 1);
    lua_setfield(L, -2, "getPosition");

    lua_pushinteger(L, objectId);
    lua_pushcclosure(L, [](lua_State* s) -> int {
        LuaEngine* eng = getInstance(s);
        int id = static_cast<int>(lua_tointeger(s, lua_upvalueindex(1)));
        int off = lua_istable(s, 1) ? 1 : 0;
        float rx = static_cast<float>(luaL_checknumber(s, 1 + off));
        float ry = static_cast<float>(luaL_checknumber(s, 2 + off));
        float rz = static_cast<float>(luaL_checknumber(s, 3 + off));
        if (eng && eng->worldRef) {
            if (auto* o = eng->worldRef->findById(id)) eng->worldRef->setObjectRotation(o, glm::vec3(rx, ry, rz));
        }
        return 0;
    }, 1);
    lua_setfield(L, -2, "setRotation");

    lua_pushinteger(L, objectId);
    lua_pushcclosure(L, [](lua_State* s) -> int {
        LuaEngine* eng = getInstance(s);
        int id = static_cast<int>(lua_tointeger(s, lua_upvalueindex(1)));
        int off = lua_istable(s, 1) ? 1 : 0;
        float drx = static_cast<float>(luaL_checknumber(s, 1 + off));
        float dry = static_cast<float>(luaL_checknumber(s, 2 + off));
        float drz = static_cast<float>(luaL_checknumber(s, 3 + off));
        if (eng && eng->worldRef) {
            if (auto* o = eng->worldRef->findById(id)) {
                eng->worldRef->setObjectRotation(o, o->rotation + glm::vec3(drx, dry, drz));
            }
        }
        return 0;
    }, 1);
    lua_setfield(L, -2, "rotate");

    lua_pushinteger(L, objectId);
    lua_pushcclosure(L, [](lua_State* s) -> int {
        LuaEngine* eng = getInstance(s);
        int id = static_cast<int>(lua_tointeger(s, lua_upvalueindex(1)));
        if (eng && eng->worldRef) {
            if (auto* o = eng->worldRef->findById(id)) {
                lua_pushnumber(s, o->rotation.x);
                lua_pushnumber(s, o->rotation.y);
                lua_pushnumber(s, o->rotation.z);
                return 3;
            }
        }
        lua_pushnumber(s, 0); lua_pushnumber(s, 0); lua_pushnumber(s, 0);
        return 3;
    }, 1);
    lua_setfield(L, -2, "getRotation");

    lua_pushinteger(L, objectId);
    lua_pushcclosure(L, [](lua_State* s) -> int {
        LuaEngine* eng = getInstance(s);
        int id = static_cast<int>(lua_tointeger(s, lua_upvalueindex(1)));
        int off = lua_istable(s, 1) ? 1 : 0;
        float sx = static_cast<float>(luaL_checknumber(s, 1 + off));
        float sy = static_cast<float>(luaL_checknumber(s, 2 + off));
        float sz = static_cast<float>(luaL_checknumber(s, 3 + off));
        if (eng && eng->worldRef) {
            if (auto* o = eng->worldRef->findById(id)) {
                eng->worldRef->setObjectScale(o,glm::max(glm::vec3(.01f),glm::vec3(sx,sy,sz)));
            }
        }
        return 0;
    }, 1);
    lua_setfield(L, -2, "setScale");

    lua_pushinteger(L, objectId);
    lua_pushcclosure(L, [](lua_State* s) -> int {
        LuaEngine* eng = getInstance(s);
        int id = static_cast<int>(lua_tointeger(s, lua_upvalueindex(1)));
        if (eng && eng->worldRef) {
            if (auto* o = eng->worldRef->findById(id)) {
                lua_pushnumber(s, o->scale.x);
                lua_pushnumber(s, o->scale.y);
                lua_pushnumber(s, o->scale.z);
                return 3;
            }
        }
        lua_pushnumber(s, 1); lua_pushnumber(s, 1); lua_pushnumber(s, 1);
        return 3;
    }, 1);
    lua_setfield(L, -2, "getScale");

    lua_pushinteger(L, objectId);
    lua_pushcclosure(L, [](lua_State* s) -> int {
        LuaEngine* eng = getInstance(s);
        int id = static_cast<int>(lua_tointeger(s, lua_upvalueindex(1)));
        if (eng && eng->worldRef) {
            glm::vec3 f = eng->worldRef->getWorldForward(id);
            lua_pushnumber(s, f.x);
            lua_pushnumber(s, f.y);
            lua_pushnumber(s, f.z);
            return 3;
        }
        lua_pushnumber(s, 0); lua_pushnumber(s, 0); lua_pushnumber(s, -1);
        return 3;
    }, 1);
    lua_setfield(L, -2, "getForward");

    lua_pushinteger(L, objectId);
    lua_pushcclosure(L, [](lua_State* s) -> int {
        LuaEngine* eng = getInstance(s);
        int id = static_cast<int>(lua_tointeger(s, lua_upvalueindex(1)));
        int off = lua_istable(s, 1) ? 1 : 0;
        float ix = static_cast<float>(luaL_checknumber(s, 1 + off));
        float iy = static_cast<float>(luaL_checknumber(s, 2 + off));
        float iz = static_cast<float>(luaL_checknumber(s, 3 + off));
        if (eng && eng->worldRef) {
            if (auto* o = eng->worldRef->findById(id)) eng->worldRef->applyImpulse(o, glm::vec3(ix, iy, iz));
        }
        return 0;
    }, 1);
    lua_setfield(L, -2, "applyImpulse");

    lua_pushinteger(L, objectId);
    lua_pushcclosure(L, [](lua_State* s) -> int {
        LuaEngine* eng = getInstance(s);
        int id = static_cast<int>(lua_tointeger(s, lua_upvalueindex(1)));
        int off = lua_istable(s, 1) ? 1 : 0;
        float r = static_cast<float>(luaL_checknumber(s, 1 + off));
        float g = static_cast<float>(luaL_checknumber(s, 2 + off));
        float b = static_cast<float>(luaL_checknumber(s, 3 + off));
        if (eng && eng->worldRef) {
            if (auto* o = eng->worldRef->findById(id)) o->mesh.albedo = glm::vec3(r, g, b);
        }
        return 0;
    }, 1);
    lua_setfield(L, -2, "setColor");

    lua_pushinteger(L, objectId);
    lua_pushcclosure(L, [](lua_State* s) -> int {
        LuaEngine* eng = getInstance(s);
        int id = static_cast<int>(lua_tointeger(s, lua_upvalueindex(1)));
        int off = lua_istable(s, 1) ? 1 : 0;
        float r = static_cast<float>(luaL_checknumber(s, 1 + off));
        float g = static_cast<float>(luaL_checknumber(s, 2 + off));
        float b = static_cast<float>(luaL_checknumber(s, 3 + off));
        float strength = static_cast<float>(luaL_optnumber(s, 4 + off, 1.0));
        if (eng && eng->worldRef) {
            if (auto* o = eng->worldRef->findById(id)) {
                o->mesh.emissionColor = glm::vec3(r, g, b);
                o->mesh.emissionStrength = strength;
            }
        }
        return 0;
    }, 1);
    lua_setfield(L, -2, "setEmission");

    lua_pushinteger(L, objectId);
    lua_pushcclosure(L, [](lua_State* s) -> int {
        LuaEngine* eng = getInstance(s);
        int id = static_cast<int>(lua_tointeger(s, lua_upvalueindex(1)));
        int off = lua_istable(s, 1) ? 1 : 0;
        bool active = (lua_toboolean(s, 1 + off) != 0);
        if (eng && eng->worldRef) {
            eng->worldRef->setObjectActive(eng->worldRef->findById(id),active);
        }
        return 0;
    }, 1);
    lua_setfield(L, -2, "setActive");

    lua_pushinteger(L, objectId);
    lua_pushcclosure(L, [](lua_State* s) -> int {
        LuaEngine* eng = getInstance(s);
        int id = static_cast<int>(lua_tointeger(s, lua_upvalueindex(1)));
        if (eng) eng->pendingDestroyIds.push_back(id);
        return 0;
    }, 1);
    lua_setfield(L, -2, "destroy");

    lua_pushinteger(L, objectId);
    lua_pushcclosure(L, [](lua_State* s) -> int {
        LuaEngine* eng = getInstance(s);
        int id = static_cast<int>(lua_tointeger(s, lua_upvalueindex(1)));
        if (eng && eng->audioRef && eng->worldRef) {
            if (auto* o = eng->worldRef->findById(id)) {
                if (o->audio.enabled && !o->audio.clipPath.empty()) {
                    eng->audioRef->playSound3D(o->audio.clipPath, eng->worldRef->getWorldPosition(id),
                        o->audio.volume, o->audio.pitch, o->audio.loop, o->audio.minDistance, o->audio.maxDistance);
                }
            }
        }
        return 0;
    }, 1);
    lua_setfield(L, -2, "playSound");

    lua_pushinteger(L, objectId);
    lua_pushcclosure(L, [](lua_State* s) -> int {
        LuaEngine* eng = getInstance(s);
        int id = static_cast<int>(lua_tointeger(s, lua_upvalueindex(1)));
        int off = lua_istable(s, 1) ? 1 : 0;
        float maxDist = static_cast<float>(luaL_optnumber(s, 1 + off, 100.0));
        if (eng && eng->worldRef) {
            glm::vec3 pos = eng->worldRef->getWorldPosition(id);
            glm::vec3 fwd = eng->worldRef->getWorldForward(id);
            RaycastHit hit = eng->worldRef->raycast(pos + fwd * 0.5f, fwd, maxDist);
            lua_newtable(s);
            lua_pushboolean(s, hit.hit); lua_setfield(s, -2, "hit");
            lua_pushinteger(s, hit.objectId); lua_setfield(s, -2, "id");
            lua_pushnumber(s, hit.distance); lua_setfield(s, -2, "distance");
            lua_pushnumber(s, hit.point.x); lua_setfield(s, -2, "x");
            lua_pushnumber(s, hit.point.y); lua_setfield(s, -2, "y");
            lua_pushnumber(s, hit.point.z); lua_setfield(s, -2, "z");
            return 1;
        }
        lua_pushnil(s);
        return 1;
    }, 1);
    lua_setfield(L, -2, "raycast");

    lua_pushinteger(L, objectId);
    lua_pushcclosure(L, [](lua_State* s) -> int {
        LuaEngine* eng = getInstance(s);
        int id = static_cast<int>(lua_tointeger(s, lua_upvalueindex(1)));
        int off = lua_istable(s, 1) ? 1 : 0;
        float fov = static_cast<float>(luaL_checknumber(s, 1 + off));
        if (eng && eng->worldRef) {
            if (auto* o = eng->worldRef->findById(id)) {
                o->camera.fov = std::clamp(fov, 10.0f, 150.0f);
            }
        }
        return 0;
    }, 1);
    lua_setfield(L, -2, "setCameraFov");

    lua_pushinteger(L, objectId);
    lua_pushcclosure(L, [](lua_State* s) -> int {
        LuaEngine* eng = getInstance(s);
        int id = static_cast<int>(lua_tointeger(s, lua_upvalueindex(1)));
        float fov = 60.0f;
        if (eng && eng->worldRef) {
            if (auto* o = eng->worldRef->findById(id)) {
                fov = o->camera.fov;
            }
        }
        lua_pushnumber(s, fov);
        return 1;
    }, 1);
    lua_setfield(L, -2, "getCameraFov");

    lua_pushinteger(L, objectId);
    lua_pushcclosure(L, [](lua_State* s) -> int {
        LuaEngine* eng = getInstance(s);
        int id = static_cast<int>(lua_tointeger(s, lua_upvalueindex(1)));
        int off = lua_istable(s, 1) ? 1 : 0;
        const char* txt = luaL_checkstring(s, 1 + off);
        if (eng && eng->worldRef) {
            if (auto* o = eng->worldRef->findById(id)) {
                o->ui.text = txt ? txt : "";
            }
        }
        return 0;
    }, 1);
    lua_setfield(L, -2, "setUiText");

    lua_pushinteger(L, objectId);
    lua_pushcclosure(L, [](lua_State* s) -> int {
        LuaEngine* eng = getInstance(s);
        int id = static_cast<int>(lua_tointeger(s, lua_upvalueindex(1)));
        std::string txt;
        if (eng && eng->worldRef) {
            if (auto* o = eng->worldRef->findById(id)) txt = o->ui.text;
        }
        lua_pushstring(s, txt.c_str());
        return 1;
    }, 1);
    lua_setfield(L, -2, "getUiText");

    lua_pushinteger(L, objectId);
    lua_pushcclosure(L, [](lua_State* s) -> int {
        LuaEngine* eng = getInstance(s);
        int id = static_cast<int>(lua_tointeger(s, lua_upvalueindex(1)));
        int off = lua_istable(s, 1) ? 1 : 0;
        float val = static_cast<float>(luaL_checknumber(s, 1 + off));
        if (eng && eng->worldRef) {
            if (auto* o = eng->worldRef->findById(id)) o->ui.value = std::clamp(val, 0.0f, 1.0f);
        }
        return 0;
    }, 1);
    lua_setfield(L, -2, "setUiValue");

    lua_pushinteger(L, objectId);
    lua_pushcclosure(L, [](lua_State* s) -> int {
        LuaEngine* eng = getInstance(s);
        int id = static_cast<int>(lua_tointeger(s, lua_upvalueindex(1)));
        int off = lua_istable(s, 1) ? 1 : 0;
        float r = static_cast<float>(luaL_checknumber(s, 1 + off));
        float g = static_cast<float>(luaL_checknumber(s, 2 + off));
        float b = static_cast<float>(luaL_checknumber(s, 3 + off));
        float a = static_cast<float>(luaL_optnumber(s, 4 + off, 1.0));
        if (eng && eng->worldRef) {
            if (auto* o = eng->worldRef->findById(id)) {
                if (o->ui.type == UIElementType::Text || o->ui.type == UIElementType::Image) {
                    o->ui.textColor = glm::vec4(r, g, b, a);
                } else {
                    o->ui.bgColor = glm::vec4(r, g, b, a);
                }
            }
        }
        return 0;
    }, 1);
    lua_setfield(L, -2, "setUiColor");

    lua_pushinteger(L, objectId);
    lua_pushcclosure(L, [](lua_State* s) -> int {
        LuaEngine* eng = getInstance(s);
        int id = static_cast<int>(lua_tointeger(s, lua_upvalueindex(1)));
        int off = lua_istable(s, 1) ? 1 : 0;
        bool vis = (lua_toboolean(s, 1 + off) != 0);
        if (eng && eng->worldRef) {
            if (auto* o = eng->worldRef->findById(id)) o->ui.visible = vis;
        }
        return 0;
    }, 1);
    lua_setfield(L, -2, "setUiVisible");

    lua_pushinteger(L, objectId);
    lua_pushcclosure(L, [](lua_State* s) -> int {
        LuaEngine* eng = getInstance(s);
        int id = static_cast<int>(lua_tointeger(s, lua_upvalueindex(1)));
        bool res = false;
        if (eng && eng->worldRef) {
            if (auto* o = eng->worldRef->findById(id)) res = o->ui.clicked;
        }
        lua_pushboolean(s, res);
        return 1;
    }, 1);
    lua_setfield(L, -2, "isUiClicked");
}

void LuaEngine::reloadScript(const std::string& path) {
    if(!L)return;
    for(auto it=objectScripts.begin();it!=objectScripts.end();){
        const auto& state=it->second;
        if(state.loadedPath!=path){++it;continue;}
        if(state.envRef!=-1){
            lua_rawgeti(L,LUA_REGISTRYINDEX,state.envRef);
            lua_getfield(L,-1,"onReload");
            if(lua_isfunction(L,-1)){
                if(lua_pcall(L,0,0,0)!=LUA_OK){
                    appendLog("[Script onReload Error] "+std::string(errorMessage(L)));
                    lua_pop(L,1);
                }
            }else lua_pop(L,1);
            lua_pop(L,1);
            luaL_unref(L,LUA_REGISTRYINDEX,state.envRef);
        }
        it=objectScripts.erase(it);
    }
}

bool LuaEngine::checkScript(const std::string& code,const std::string& name,std::string& message,int& line) {
    line=0;message.clear();
    if(!L){message="Lua is unavailable";return false;}
    const size_t bom=code.compare(0,3,"\xef\xbb\xbf")==0?3:0;
    int top=lua_gettop(L);
    int status=luaL_loadbufferx(L,code.data()+bom,code.size()-bom,("@"+name).c_str(),"t");
    if(status!=LUA_OK){
        if(auto* value=lua_tostring(L,-1))message=value;
        auto colon=message.find(':');
        if(colon!=std::string::npos){
            char* end=nullptr;
            auto n=std::strtol(message.c_str()+colon+1,&end,10);
            if(n>0 && end && *end==':'){line=int(n);message=std::string(end+1);}
        }
    }
    lua_settop(L,top);
    return status==LUA_OK;
}

std::vector<std::string> LuaEngine::symbols(const std::string& module){
    std::vector<std::string> result;
    if(!L)return result;
    int top=lua_gettop(L);
    if(module=="self")pushSelfTable(0,"");
    else {
        lua_pushglobaltable(L);
        if(!module.empty()){lua_pushlstring(L,module.data(),module.size());lua_rawget(L,-2);}
    }
    if(lua_istable(L,-1)){
        lua_pushnil(L);
        while(lua_next(L,-2)){
            if(lua_type(L,-2)==LUA_TSTRING){
                std::string id=lua_tostring(L,-2);
                if(!id.empty() && id[0]!='_')result.push_back(id+(lua_isfunction(L,-1)?"()":""));
            }
            lua_pop(L,1);
        }
    }
    lua_settop(L,top);
    std::sort(result.begin(),result.end());
    return result;
}

bool LuaEngine::checkComponents(const std::vector<SceneObject>& objects,const std::string& dir,
                                std::string& error,std::string& file,int& line){
    std::unordered_set<std::string> seen;
    for(const auto& obj:objects){
        if(!obj.script.enabled || obj.script.scriptPath.empty())continue;
        const auto& name=obj.script.scriptPath;
        if(!seen.insert(name).second)continue;
        const auto leaf=std::filesystem::u8path(name);
        if(leaf.filename()!=leaf || leaf.extension()!=".lua"){
            error=obj.name+" needs a .lua file in Assets/Scripts";
            return false;
        }
        std::ifstream in(std::filesystem::u8path(dir)/leaf,std::ios::binary);
        if(!in){
            error="Cannot read Scripts/"+name+" on "+obj.name;
            return false;
        }
        std::ostringstream data;
        data<<in.rdbuf();
        if(in.bad()){
            error="Could not read "+name;
            return false;
        }
        if(!checkScript(data.str(),name,error,line)){
            file=name;
            error=name+":"+std::to_string(line)+" "+error;
            return false;
        }
    }
    return true;
}

void LuaEngine::updateObjectScripts(World& world, const std::string& scriptsDir, float dt) {
    if (!L) return;

    if(renderRef && renderRef->getEnvironment()){
        if(auto* rig=renderRef->getEnvironment()->viewRig())rig->visible=false;
    }
    std::vector<int> activeIds;
    activeIds.reserve(world.getObjects().size());
    for (const auto& obj : world.getObjects()) {
        if (obj.script.enabled && !obj.script.scriptPath.empty() && world.isGloballyActive(obj.id)) {
            activeIds.push_back(obj.id);
        }
    }

    for (int objId : activeIds) {
        SceneObject* obj = world.findById(objId);
        if (!obj || !world.isGloballyActive(objId) || !obj->script.enabled || obj->script.scriptPath.empty()) continue;

        std::string objName = obj->name;
        bool started = obj->script.started;
        auto& st = objectScripts[objId];
        std::string fullPath = scriptsDir + "/" + obj->script.scriptPath;

        if (st.loadedPath != fullPath) {
            if (st.envRef != -1) {
                luaL_unref(L, LUA_REGISTRYINDEX, st.envRef);
                st.envRef = -1;
            }
            st.loadedPath = fullPath;
            st.failed = false;
            obj->script.started = false;
            started = false;

            std::filesystem::path scriptFsPath = std::filesystem::u8path(fullPath);
            if (!std::filesystem::exists(scriptFsPath)) {
                appendLog("[Script Error] File not found: " + fullPath);
                st.failed = true;
                continue;
            }

            std::ifstream scriptIn(scriptFsPath, std::ios::binary);
            if (!scriptIn.is_open()) {
                appendLog("[Script Error] Cannot open: " + fullPath);
                st.failed = true;
                continue;
            }
            std::stringstream scriptBuf;
            scriptBuf << scriptIn.rdbuf();
            std::string scriptSrc = scriptBuf.str();

            if(scriptSrc.compare(0,3,"\xef\xbb\xbf")==0)scriptSrc.erase(0,3);
            if (luaL_loadbufferx(L, scriptSrc.data(), scriptSrc.size(), ("@"+obj->script.scriptPath).c_str(),"t") != LUA_OK) {
                appendLog("[Script Syntax Error] " + std::string(errorMessage(L)));
                lua_pop(L, 1);
                st.failed = true;
                continue;
            }

            // Create isolated _ENV with __index = _G
            lua_newtable(L);
            lua_newtable(L);
            lua_getglobal(L, "_G");
            lua_setfield(L, -2, "__index");
            lua_setmetatable(L, -2);
            lua_pushvalue(L, -1);
            st.envRef = luaL_ref(L, LUA_REGISTRYINDEX);
            lua_setupvalue(L, -2, 1);

            if (lua_pcall(L, 0, 0, 0) != LUA_OK) {
                appendLog("[Script Init Error] " + std::string(errorMessage(L)));
                lua_pop(L, 1);
                st.failed = true;
                continue;
            }
        }

        if (st.failed || st.envRef == -1) continue;

        lua_rawgeti(L, LUA_REGISTRYINDEX, st.envRef);
        if (!lua_istable(L, -1)) {
            appendLog("[Script Error] Environment is not a table for: " + objName);
            lua_pop(L, 1);
            st.failed = true;
            continue;
        }

        if (!started) {
            if (SceneObject* cur = world.findById(objId)) cur->script.started = true;
            lua_getfield(L, -1, "onStart");
            if (lua_isfunction(L, -1)) {
                pushSelfTable(objId, objName);
                if (lua_pcall(L, 1, 0, 0) != LUA_OK) {
                    appendLog("[Script onStart Error] " + std::string(errorMessage(L)));
                    lua_pop(L, 1);
                    st.failed = true;
                }
            } else {
                lua_pop(L, 1);
            }
        }

        if (!st.failed) {
            if (SceneObject* cur = world.findById(objId)) {
                lua_getfield(L, -1, "onUpdate");
                if (lua_isfunction(L, -1)) {
                    pushSelfTable(cur->id, cur->name);
                    lua_pushnumber(L, dt);
                    if (lua_pcall(L, 2, 0, 0) != LUA_OK) {
                        appendLog("[Script onUpdate Error] " + std::string(errorMessage(L)));
                        lua_pop(L, 1);
                        st.failed = true;
                    }
                } else {
                    lua_pop(L, 1);
                }
            }
        }
        lua_pop(L, 1); // pop env table
    }

    if (!pendingDestroyIds.empty()) {
        for (int id : pendingDestroyIds) {
            world.deleteObject(id);
        }
        pendingDestroyIds.clear();
    }
}

void LuaEngine::dispatchCollisions(World& world, const std::vector<CollisionEvent>& collisions) {
    if (!L || collisions.empty()) return;

    auto notifyOne=[&](int selfId,int otherId,const CollisionEvent& contact,bool flipped,const char* method){
        auto it=objectScripts.find(selfId);
        if(it==objectScripts.end() || it->second.failed || it->second.envRef==-1)return;
        auto* self=world.findById(selfId);auto* other=world.findById(otherId);
        if(!self || !other || !world.isGloballyActive(selfId))return;
        int top=lua_gettop(L);
        lua_rawgeti(L,LUA_REGISTRYINDEX,it->second.envRef);
        if(lua_istable(L,-1)){
            lua_getfield(L,-1,method);
            if(lua_isfunction(L,-1)){
                pushSelfTable(selfId,self->name);pushSelfTable(otherId,other->name);
                lua_createtable(L,0,9);
                auto set=[&](const char* key,double number){lua_pushnumber(L,number);lua_setfield(L,-2,key);};
                auto n=contact.normal*(flipped?-1.f:1.f);
                set("x",contact.point.x);set("y",contact.point.y);set("z",contact.point.z);
                set("nx",n.x);set("ny",n.y);set("nz",n.z);set("impulse",contact.impulse);
                lua_pushboolean(L,contact.trigger);lua_setfield(L,-2,"trigger");
                if(lua_pcall(L,3,0,0)!=LUA_OK){
                    auto* msg=lua_tostring(L,-1);
                    appendLog(std::string("[Script ")+method+"] "+(msg?msg:"Callback failed"));
                    if(auto current=objectScripts.find(selfId);current!=objectScripts.end())current->second.failed=true;
                }
            }
        }
        lua_settop(L,top);
    };
    static const char* methods[2][3]={{"onCollisionEnter","onCollisionStay","onCollisionExit"},
                                      {"onTriggerEnter","onTriggerStay","onTriggerExit"}};
    for(auto& ev:collisions){
        auto method=methods[ev.trigger][ev.phase];
        notifyOne(ev.objectA,ev.objectB,ev,false,method);
        notifyOne(ev.objectB,ev.objectA,ev,true,method);
        if(ev.phase!=CollisionEvent::Exit){
            notifyOne(ev.objectA,ev.objectB,ev,false,"onCollision");
            notifyOne(ev.objectB,ev.objectA,ev,true,"onCollision");
        }
    }

    if (!pendingDestroyIds.empty()) {
        for (int id : pendingDestroyIds) {
            world.deleteObject(id);
        }
        pendingDestroyIds.clear();
    }
}

void LuaEngine::dispatchUIClicks(const std::vector<int>& clickedIds) {
    if (!L || clickedIds.empty()) return;
    for (int id : clickedIds) {
        auto it = uiClickCallbacks.find(id);
        if (it != uiClickCallbacks.end() && it->second != -1) {
            lua_rawgeti(L, LUA_REGISTRYINDEX, it->second);
            if (lua_isfunction(L, -1)) {
                lua_pushinteger(L, id);
                if (lua_pcall(L, 1, 0, 0) != LUA_OK) {
                    appendLog("[UI onClick Error] " + std::string(errorMessage(L)));
                    lua_pop(L, 1);
                }
            } else {
                lua_pop(L, 1);
            }
        }
        // Also support onClick(self) in attached object script if UI element is a SceneObject
        auto sit = objectScripts.find(id);
        if (sit != objectScripts.end() && !sit->second.failed && sit->second.envRef != -1 && worldRef) {
            if (const SceneObject* obj = worldRef->findById(id)) {
                lua_rawgeti(L, LUA_REGISTRYINDEX, sit->second.envRef);
                if (lua_istable(L, -1)) {
                    lua_getfield(L, -1, "onClick");
                    if (lua_isfunction(L, -1)) {
                        pushSelfTable(obj->id, obj->name);
                        if (lua_pcall(L, 1, 0, 0) != LUA_OK) {
                            appendLog("[Script onClick Error] " + std::string(errorMessage(L)));
                            lua_pop(L, 1);
                            sit->second.failed = true;
                        }
                    } else {
                        lua_pop(L, 1);
                    }
                }
                lua_pop(L, 1);
            }
        }
    }
}

bool LuaEngine::runScript(const std::string& code, std::string* outError) {
    if (!L) return false;
    if (luaL_loadstring(L, code.c_str()) != LUA_OK) {
        std::string err = errorMessage(L);
        lua_pop(L, 1);
        appendLog("[Lua Syntax Error] " + err);
        if (outError) *outError = err;
        return false;
    }

    if (lua_pcall(L, 0, 0, 0) != LUA_OK) {
        std::string err = errorMessage(L);
        lua_pop(L, 1);
        appendLog("[Lua Runtime Error] " + err);
        if (outError) *outError = err;
        return false;
    }

    lua_getglobal(L, "onStart");
    if (lua_isfunction(L, -1)) {
        if (lua_pcall(L, 0, 0, 0) != LUA_OK) {
            std::string err = errorMessage(L);
            lua_pop(L, 1);
            appendLog("[Lua onStart Error] " + err);
            if (outError) *outError = err;
            return false;
        }
    } else {
        lua_pop(L, 1);
    }

    lua_getglobal(L, "onUpdate");
    updateActive = lua_isfunction(L, -1);
    lua_pop(L, 1);

    appendLog("[Lua] Script loaded." + std::string(updateActive ? " onUpdate(dt) active." : ""));
    return true;
}

void LuaEngine::callUpdate(float dt) {
    if (!L || !updateActive) return;
    lua_getglobal(L, "onUpdate");
    if (!lua_isfunction(L, -1)) {
        lua_pop(L, 1);
        updateActive = false;
        return;
    }
    lua_pushnumber(L, dt);
    if (lua_pcall(L, 1, 0, 0) != LUA_OK) {
        std::string err = errorMessage(L);
        lua_pop(L, 1);
        appendLog("[Lua onUpdate Error] " + err);
        updateActive = false;
    }

    if (!pendingDestroyIds.empty() && worldRef) {
        for (int id : pendingDestroyIds) {
            worldRef->deleteObject(id);
        }
        pendingDestroyIds.clear();
    }
}

} // namespace Flux
