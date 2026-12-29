#include "editor/ControlDeck.h"
#include "editor/StudioIcons.h"
#include "editor/StudioWidgets.h"
#include "editor/Telemetry.h"
#include "renderer/RenderSystem.h"
#include "scene/World.h"
#include "camera.h"
#include <imgui_internal.h>
#include <functional>
#include <string_view>

namespace Flux::Studio {
namespace {
using Page=ControlDeck::Page;
constexpr const char* pages[]={"Scene","Rendering","Physics","Lighting","Debug","Settings","Pinned"};
constexpr const char* actions[]={"Move","Rotate","Scale","Frame selection","Snap","Grid"};
constexpr const char* diagnostics[]={"Lit","Base color","Normals","Roughness","Depth","Occlusion"};

// The catalog only stores identifiers and callbacks. Resolve all references against
// the current scene on each draw, including after undo and project changes.
struct Context {
    World& world;
    RenderSystem& renderer;
    RenderSettings& s;
    SceneObject* selected;
    Telemetry& hud;
    bool& blur;
    float& uiScale;
    bool& snap;
    float &move,&rotate,&scale;
    Camera& cam;
    ControlDeck& deck;
    bool env;
    bool rebuild=false,resetHistory=false;
};

enum Scope { Any, Environment, Standard, Body, Collider, Piece, Controller, Light };
struct Row {
    Page page;
    const char* group;
    std::string id;
    const char* title;
    Scope scope;
    std::function<void(Context&,const char*)> edit;

    bool available(bool env,const SceneObject* object) const {
        switch(scope){
        case Environment:return env;
        case Standard:return !env;
        case Body:return object && object->rigidbody.enabled;
        case Collider:{
            if(!object || !object->collider.enabled || object->character.enabled ||
               object->softbody.enabled || object->mesh.shape==ObjectShape::SetPiece)return false;
            const auto shape=object->collider.shape;
            if(id=="shape")return true;
            if(shape==ColliderShape::None)return false;
            if(id=="convex")return shape==ColliderShape::Mesh;
            if(id=="colliderRadius")return shape==ColliderShape::Sphere ||
                shape==ColliderShape::Capsule || shape==ColliderShape::Cylinder;
            if(id=="colliderHeight")return shape==ColliderShape::Capsule || shape==ColliderShape::Cylinder;
            if(id=="colliderSize")return shape==ColliderShape::Box || shape==ColliderShape::Plane ||
                shape==ColliderShape::Mesh;
            return true;
        }
        case Piece:return object && object->mesh.shape==ObjectShape::SetPiece;
        case Controller:return object && object->character.enabled;
        case Light:
            if(!object || !object->light.enabled)return false;
            if(id=="localCone")return object->light.type==LightType::Spot;
            if(id=="localRange")return object->light.type!=LightType::Directional;
            return true;
        default:return true;
        }
    }
};

// Keep dependent properties discoverable through search. Explain why a given
// control is unavailable instead of silently writing a value with no effect.
const char* inactive(const Row& r,const Context& c){
    const std::string_view key=r.id;
    if(c.env && !c.s.bodyLens && std::string_view(r.group)=="Optics" && key!="lens")
        return "Enable Body camera first";
    if(key=="adaptation" && !c.s.autoExposure)return "Enable Auto exposure first";
    if((key=="ssaoRadius" || key=="ssaoIntensity") && !c.s.ssaoEnabled && c.s.diagnostic!=5)
        return "Enable SSAO or select Occlusion in Debug";
    if(key=="reflectStrength" && !c.s.screenReflections)return "Enable Screen space (SSR) first";
    if(key=="split" && !c.s.compareGrade)return "Enable Compare grade first";
    if((key=="mass" || key=="bodyGravity" || key=="continuous") && c.selected->rigidbody.isKinematic)
        return "Turn off Kinematic to use a dynamic body";
    if((key=="spaceColor" || key=="stars" || key=="nebula") && c.s.skyMode!=0)
        return "Choose Space under Sky mode";
    if(key=="starBrightness" && c.s.skyMode==2)return "Select Space or Cubemap to render the star";
    if(key=="shadowRange" || key=="lightNear" || key=="lightFar")
        return c.s.shadowsEnabled?nullptr:"Enable Cast shadows first";
    if(std::string_view(r.group)=="Volumetric light" && key!="volumetric"){
        if(!c.s.volumetricEnabled)return "Enable Volumetric light first";
        if(c.env && !c.s.shadowsEnabled)return "Enable Cast shadows first";
    }
    if(std::string_view(r.group)=="Fog volume"){
        if(!c.s.volumetricEnabled)return "Enable Volumetric light first";
        if(key!="fogVolume" && !c.s.fogZoneEnabled)return "Enable Fog zone first";
    }
    return nullptr;
}

bool vectorField(const char* name,glm::vec3& value,float step=.02f,float low=-10000,float high=10000){
    ImGui::TextColored(ImGui::ColorConvertU32ToFloat4(label),"%s",name);
    ImGui::SetNextItemWidth(-1);
    pushMono();
    bool changed=ImGui::DragFloat3("##xyz",&value.x,step,low,high,"%.2f",ImGuiSliderFlags_AlwaysClamp);
    ImGui::PopFont();
    return changed;
}
template<size_t N>
bool choice(const char* title,int& index,const char* const (&names)[N]){
    field(title);
    bool changed=ImGui::Combo("##choice",&index,names,int(N));
    ImGui::PopID();
    return changed;
}
void bind(Context& c,const char* name,int slot){
    auto& deck=c.deck;
    bool active=deck.listening==slot;
    float w=ImGui::GetContentRegionAvail().x;
    float keyWidth=active?96.f:56.f;
    float text=ImGui::CalcTextSize(name).x;
    ImGui::AlignTextToFramePadding();
    ImGui::TextColored(ImGui::ColorConvertU32ToFloat4(label),"%s",name);
    if(w>text+keyWidth+8)ImGui::SameLine(0,w-text-keyWidth);
    pushMono();
    char key[]={deck.keys[slot],0};
    ImGui::PushStyleColor(ImGuiCol_Button,active?accent:IM_COL32(39,44,52,255));
    ImGui::PushStyleColor(ImGuiCol_ButtonHovered,active?accent:IM_COL32(42,70,88,255));
    ImGui::PushStyleColor(ImGuiCol_Text,active?base:white);
    if(ImGui::Button(active?"A-Z ...":key,{keyWidth,0}))deck.listening=active?-1:slot;
    ImGui::PopStyleColor(3);
    ImGui::PopFont();
    ImGui::SetItemTooltip("Click to change the key. Escape cancels");
}

std::vector<Row> makeRows(){
    std::vector<Row> rows;
    Page page=Page::Rendering;
    const char* section="";
    Scope scope=Any;
    auto group=[&](Page p,const char* heading,Scope mode=Any){page=p;section=heading;scope=mode;};
    auto add=[&](const char* id,const char* title,auto widget){
        rows.push_back({page,section,id,title,scope,widget});
    };
    auto toggleSetting=[&](const char* id,const char* title,bool RenderSettings::*value){
        add(id,title,[value](Context& c,const char* n){c.resetHistory|=flag(n,c.s.*value);});
    };
    auto adjust=[&](const char* id,const char* title,float RenderSettings::*value,float lo,float hi,
                    const char* fmt="%.2f",bool log=false){
        add(id,title,[=](Context& c,const char* n){slider(n,c.s.*value,lo,hi,fmt,log);});
    };

    group(Page::Rendering,"Tone");
    adjust("exposure","Exposure",&RenderSettings::exposure,.1f,4,"%.2f x",true);
    adjust("bloom","Bloom",&RenderSettings::bloom,0,3);
    adjust("contrast","Contrast",&RenderSettings::contrast,.4f,1.8f);
    adjust("saturation","Saturation",&RenderSettings::saturation,0,2);
    add("balance","Color balance",[](Context& c,const char* n){color(n,c.s.colorBalance);});
    scope=Environment;
    toggleSetting("autoExposure","Auto exposure",&RenderSettings::autoExposure);
    adjust("adaptation","Adaptation",&RenderSettings::adaptation,.05f,4,"%.2f x",true);
    group(Page::Rendering,"Image quality");
    scope=Environment;
    toggleSetting("taa","Temporal AA (TAA)",&RenderSettings::fxaaEnabled);
    scope=Standard;
    toggleSetting("fxaa","FXAA",&RenderSettings::fxaaEnabled);
    scope=Any;
    toggleSetting("ssao","SSAO",&RenderSettings::ssaoEnabled);
    adjust("ssaoRadius","AO radius",&RenderSettings::ssaoRadius,.05f,1.6f,"%.2f m");
    adjust("ssaoIntensity","AO strength",&RenderSettings::ssaoIntensity,0,2.5f);
    group(Page::Rendering,"Depth of field");
    adjust("focus","Focus distance",&RenderSettings::focusDistance,.15f,150,"%.2f m",true);
    adjust("aperture","Lens blur",&RenderSettings::apertureBlur,0,14,"%.1f px");
    group(Page::Rendering,"Optics",Environment);
    toggleSetting("lens","Body camera",&RenderSettings::bodyLens);
    auto lens=[&](const char* id,const char* title,float RenderSettings::*value,float cap,float envCap,const char* fmt){
        add(id,title,[=](Context& c,const char* n){
            slider(n,c.s.*value,0,c.env?envCap:cap,fmt);
        });
    };
    lens("shutter","Shutter",&RenderSettings::shutterMs,16,16,"%.1f ms");
    scope=Any;
    lens("barrel","Fisheye",&RenderSettings::fisheye,.6f,.52f,"%.3f");
    lens("vignette","Vignette",&RenderSettings::vignetteStrength,.7f,.7f,"%.2f");
    lens("fringe","Chromatic aberration",&RenderSettings::chromaticAberration,.04f,4,"%.3f");
    lens("grain","Film grain",&RenderSettings::filmGrain,1,.08f,"%.3f");

    group(Page::Physics,"World gravity");
    auto gravity=[&](const char* id,const char* name,int axis){
        add(id,name,[axis](Context& c,const char* n){
            auto g=c.world.getGravity();
            if(slider(n,g[axis],-50,50))c.world.setGravity(g);
        });
    };
    gravity("gravityX","Gravity X",0);
    gravity("gravityY","Gravity Y",1);
    gravity("gravityZ","Gravity Z",2);
    add("gravityPresets","Earth / Zero gravity",[](Context& c,const char*){
        float w=ImGui::GetContentRegionAvail().x;
        if(ImGui::Button("Earth",{(w-8)*.5f,0}))c.world.setGravity({0,-9.81f,0});
        ImGui::SameLine(0,8);
        if(ImGui::Button("Zero G",{-1,0}))c.world.setGravity(glm::vec3(0));
    });

    group(Page::Physics,"Rigidbody",Body);
    auto rbFlag=[&](const char* id,const char* name,bool RigidbodyComponent::*value){
        add(id,name,[=](Context& c,const char* n){c.rebuild|=flag(n,c.selected->rigidbody.*value);});
    };
    auto rbValue=[&](const char* id,const char* name,float RigidbodyComponent::*value,float lo,float hi){
        add(id,name,[=](Context& c,const char* n){
            auto& rb=c.selected->rigidbody;
            bool mass=value==&RigidbodyComponent::mass;
            c.rebuild|=slider(n,rb.*value,lo,hi,mass?"%.2f kg":"%.2f",mass);
        });
    };
    rbFlag("kinematic","Kinematic",&RigidbodyComponent::isKinematic);
    rbValue("mass","Mass",&RigidbodyComponent::mass,.005f,10000);
    rbValue("bodyGravity","Gravity scale",&RigidbodyComponent::gravityScale,-3,5);
    rbFlag("continuous","Continuous collision",&RigidbodyComponent::continuous);
    rbValue("friction","Friction",&RigidbodyComponent::friction,0,2);
    rbValue("bounce","Bounce",&RigidbodyComponent::restitution,0,1);
    rbValue("linearDrag","Linear drag",&RigidbodyComponent::linearDamping,0,1);
    rbValue("angularDrag","Angular drag",&RigidbodyComponent::angularDamping,0,1);
    rbFlag("lockX","Lock rotation X",&RigidbodyComponent::freezeRotationX);
    rbFlag("lockY","Lock rotation Y",&RigidbodyComponent::freezeRotationY);
    rbFlag("lockZ","Lock rotation Z",&RigidbodyComponent::freezeRotationZ);

    group(Page::Physics,"Collider",Piece);
    add("libraryCollider","Mesh collision",[](Context& c,const char* n){
        c.rebuild|=flag(n,c.selected->mesh.libraryCollision);
    });
    scope=Collider;
    add("shape","Shape",[](Context& c,const char* n){
        const char* names[]={"None","Box","Sphere","Capsule","Cylinder","Plane","Mesh"};
        auto& shape=c.selected->collider.shape;
        int kind=int(shape);
        if(choice(n,kind,names)){shape=ColliderShape(kind);c.rebuild=true;}
    });
    add("colliderCenter","Center",[](Context& c,const char* n){
        c.rebuild|=vectorField(n,c.selected->collider.center);
    });
    add("colliderSize","Size",[](Context& c,const char* n){
        auto& a=c.selected->collider;
        c.rebuild|=vectorField(n,a.size,.02f,.001f);
    });
    add("colliderRadius","Radius",[](Context& c,const char* n){
        c.rebuild|=slider(n,c.selected->collider.radius,.005f,100,"%.3f m",true);
    });
    add("colliderHeight","Height",[](Context& c,const char* n){
        c.rebuild|=slider(n,c.selected->collider.height,.01f,100,"%.2f m",true);
    });
    add("convex","Convex hull",[](Context& c,const char* n){
        c.rebuild|=flag(n,c.selected->collider.isConvex);
    });
    add("trigger","Trigger",[](Context& c,const char* n){c.rebuild|=flag(n,c.selected->collider.isTrigger);});

    group(Page::Physics,"Character controller",Controller);
    add("walk","Speed",[](Context& c,const char* n){slider(n,c.selected->character.moveSpeed,0,25,"%.2f m/s");});
    add("jump","Jump speed",[](Context& c,const char* n){slider(n,c.selected->character.jumpForce,0,20,"%.2f m/s");});
    add("charGravity","Gravity",[](Context& c,const char* n){slider(n,c.selected->character.gravity,0,50);});
    add("slope","Max slope",[](Context& c,const char* n){slider(n,c.selected->character.slopeLimit,0,85,"%.1f deg");});
    add("stepHeight","Step height",[](Context& c,const char* n){slider(n,c.selected->character.stepHeight,0,.85f,"%.2f m");});
    add("groundGrace","Edge grace",[](Context& c,const char* n){slider(n,c.selected->character.groundGrace,0,.4f,"%.3f s");});
    add("jumpBuffer","Jump buffer",[](Context& c,const char* n){slider(n,c.selected->character.jumpBuffer,0,.4f,"%.3f s");});

    group(Page::Lighting,"Direct light");
    toggleSetting("shadows","Cast shadows",&RenderSettings::shadowsEnabled);
    scope=Environment;
    adjust("sunPower","Sun intensity",&RenderSettings::sunPower,0,4,"%.2f x");
    add("sunTint","Sun tint",[](Context& c,const char* n){color(n,c.s.sunTint);});
    toggleSetting("flashlight","Flashlight",&RenderSettings::flashlight);
    scope=Standard;
    add("lightIntensity","Intensity",[](Context& c,const char* n){
        float v=c.world.getLightIntensity();if(slider(n,v,.2f,25))c.world.setLightIntensity(v);
    });
    add("lightColor","Color",[](Context& c,const char* n){
        auto v=c.world.getLightColor();if(color(n,v))c.world.setLightColor(v);
    });
    add("lightPos","Position",[](Context& c,const char* n){
        auto v=c.world.getLightPos();if(vectorField(n,v,.2f))c.world.setLightPos(v);
    });
    adjust("shadowRange","Shadow extent",&RenderSettings::shadowOrthoSize,8,50,"%.1f m");
    add("lightNear","Shadow near",[](Context& c,const char* n){
        slider(n,c.s.lightNearPlane,.01f,std::max(.02f,c.s.lightFarPlane-.1f),"%.2f m",true);
    });
    add("lightFar","Shadow far",[](Context& c,const char* n){
        slider(n,c.s.lightFarPlane,c.s.lightNearPlane+.1f,std::max(400.f,c.s.lightNearPlane+1),"%.1f m");
    });

    group(Page::Lighting,"Selected light",Light);
    add("localColor","Light color",[](Context& c,const char* n){color(n,c.selected->light.color);});
    add("localPower","Intensity",[](Context& c,const char* n){slider(n,c.selected->light.intensity,.1f,30);});
    add("localRange","Range",[](Context& c,const char* n){slider(n,c.selected->light.range,1,100,"%.1f m");});
    add("localCone","Spot cutoff",[](Context& c,const char* n){slider(n,c.selected->light.spotCutoffDeg,5,75,"%.1f deg");});

    group(Page::Lighting,"Environment",Environment);
    toggleSetting("bakedLighting","Baked lighting",&RenderSettings::bakedLighting);
    group(Page::Lighting,"Reflections",Environment);
    toggleSetting("planar","Planar",&RenderSettings::planarReflections);
    toggleSetting("ssr","Screen space (SSR)",&RenderSettings::screenReflections);
    adjust("reflectStrength","SSR strength",&RenderSettings::reflectStrength,0,1);
    group(Page::Lighting,"Sky",Standard);
    add("sky","Sky mode",[](Context& c,const char* n){
        const char* names[]={"Space","Cubemap","Studio"};
        c.resetHistory|=choice(n,c.s.skyMode,names);
    });
    add("spaceColor","Space color",[](Context& c,const char* n){color(n,c.s.spaceBgColor);});
    adjust("stars","Star density",&RenderSettings::starDensity,0,2.5f);
    adjust("starBrightness","Star brightness",&RenderSettings::starBrightness,.5f,5);
    adjust("nebula","Nebula",&RenderSettings::nebulaIntensity,0,2);

    group(Page::Lighting,"Volumetric light");
    toggleSetting("volumetric","Volumetric light",&RenderSettings::volumetricEnabled);
    add("raySteps","Ray steps",[](Context& c,const char* n){whole(n,&c.s.volumetricSteps,c.env?8:12,96);});
    add("fogDensity","Fog density",[](Context& c,const char* n){slider(n,c.s.fogDensity,0,c.env?.02f:.05f,"%.4f");});
    add("shafts","Light shafts",[](Context& c,const char* n){slider(n,c.s.volumetricIntensity,0,c.env?1.8f:5.f);});
    scope=Standard;
    adjust("anisotropy","Anisotropy",&RenderSettings::scatteringG,-.85f,.9f);
    adjust("rayLength","Ray distance",&RenderSettings::maxRayDistance,20,150,"%.1f m");
    group(Page::Lighting,"Fog volume",Standard);
    toggleSetting("fogVolume","Fog zone",&RenderSettings::fogZoneEnabled);
    add("fogCenter","Zone center",[](Context& c,const char* n){vectorField(n,c.s.fogZoneCenter,.25f);});
    adjust("fogRadius","Zone radius",&RenderSettings::fogZoneRadius,2,40,"%.2f m");
    adjust("zoneDensity","Zone density",&RenderSettings::fogZoneDensity,0,.3f,"%.3f");

    group(Page::Debug,"Viewport HUD");
    add("hudStats","Performance",[](Context& c,const char* n){flag(n,c.hud.stats);});
    add("hudModes","Active shaders",[](Context& c,const char* n){flag(n,c.hud.modes);});
    add("hudPosition","Coordinates & keys",[](Context& c,const char* n){flag(n,c.hud.coordinates);});
    add("hudReset","Reset HUD positions",[](Context& c,const char* n){if(ImGui::Button(n,{-1,0}))c.hud.reset();});
    group(Page::Debug,"View modes");
    add("diagnostic","Display",[](Context& c,const char* n){
        if(choice(n,c.s.diagnostic,diagnostics)){c.resetHistory=true;c.s.compareGrade=false;}
    });
    add("compare","Compare grade",[](Context& c,const char* n){
        if(flag(n,c.s.compareGrade)){c.resetHistory=true;c.s.diagnostic=0;}
    });
    adjust("split","Split position",&RenderSettings::comparisonSplit,.005f,.995f);

    group(Page::Settings,"Editor");
    add("blur","Glass blur",[](Context& c,const char* n){flag(n,c.blur);});
    add("uiScale","UI scale",[](Context& c,const char* n){slider(n,c.uiScale,.8f,1.35f,"%.2f x");});
    add("grid","Floor grid",[](Context& c,const char* n){flag(n,c.s.showEditorGrid);});
    add("fov","Field of view",[](Context& c,const char* n){slider(n,c.cam.Zoom,24.f,105.f,"%.1f deg");});
    add("fly","Fly speed",[](Context& c,const char* n){slider(n,c.cam.MovementSpeed,.7f,25,"%.1f m/s");});
    group(Page::Settings,"Transform snapping");
    add("snap","Snapping",[](Context& c,const char* n){flag(n,c.snap);});
    add("snapMove","Move step",[](Context& c,const char* n){slider(n,c.move,.01f,10,"%.2f m",true);});
    add("snapRotate","Rotate step",[](Context& c,const char* n){slider(n,c.rotate,.5f,90,"%.1f deg",true);});
    add("snapScale","Scale step",[](Context& c,const char* n){slider(n,c.scale,.01f,2,"%.2f x",true);});
    group(Page::Settings,"Shortcuts");
    const char* keyIDs[]={"bindMove","bindRotate","bindScale","bindFrame","bindSnap","bindGrid"};
    for(int i=0;i<6;i++)add(keyIDs[i],actions[i],[i](Context& c,const char* n){bind(c,n,i);});
    add("resetKeys","Restore default keys",[](Context& c,const char* n){
        if(ImGui::Button(n,{-1,0})){c.deck.keys="WERFGH";c.deck.listening=-1;}
    });
    return rows;
}
const auto& controls(){
    static const auto data=makeRows();
    return data;
}


// Paint groups behind their controls once their measured height is known.
// Only pin IDs are retained, never pointers into a scene or physics world.
struct Card {
    ImDrawList* dl=ImGui::GetWindowDrawList();
    ImVec2 origin{};
    float width=0,header=0,fold=1;
    std::string_view heading;
    bool opened=false;
    void finish(){
        if(heading.empty())return;
        if(fold<1.f)ImGui::PopClipRect();
        ImGui::GetCurrentWindow()->ContentRegionRect.Max.x+=8;
        ImGui::Unindent(8);
        ImGui::PopStyleVar();
        ImGui::EndGroup();
        auto end=ImGui::GetItemRectMax();
        end.x=origin.x+width;
        if(opened)ImGui::GetStateStorage()->SetFloat(ImGui::GetID("##bodyHeight"),end.y-origin.y-header);
        end.y=origin.y+header+(end.y-origin.y-header+8.f)*fold;
        bool hot=ImGui::IsWindowHovered() && ImGui::IsMouseHoveringRect(origin,end);
        float t=ease(ImGui::GetID("##hover"),hot?1.f:0.f);
        dl->ChannelsSetCurrent(0);
        dl->AddRectFilled(origin,end,ImGui::GetColorU32(mix(IM_COL32(28,29,35,206),IM_COL32(31,35,43,222),t)),12);
        dl->AddRect(origin,end,ImGui::GetColorU32(mix(stroke,IM_COL32(56,189,248,77),t)),12);
        dl->ChannelsMerge();
        ImGui::PopID();
        if(fold<1.f){
            // EndGroup measured a full layout. Expose only the animated extent to
            // subsequent cards, the scroll bar and keyboard navigation.
            auto& dc=ImGui::GetCurrentWindow()->DC;
            dc.CursorMaxPos.y=end.y;
            ImGui::SetCursorScreenPos({origin.x,end.y+ImGui::GetStyle().ItemSpacing.y});
        }
        ImGui::Dummy({0,fold==1.f?12.f:4.f});
        heading={};
    }
    void start(const char* name,bool jump){
        finish();
        heading=name;
        ImGui::PushID(name);
        origin=ImGui::GetCursorScreenPos();
        width=std::max(1.f,ImGui::GetContentRegionAvail().x);
        ImGui::BeginGroup();
        dl->ChannelsSplit(2);
        dl->ChannelsSetCurrent(1);
        auto* storage=ImGui::GetStateStorage();
        auto id=ImGui::GetID("##expanded");
        opened=storage->GetBool(id,true);
        float h=header=ImGui::GetFrameHeight()+8;
        bool click=ImGui::InvisibleButton("##fold",{width,h},ImGuiButtonFlags_EnableNav);
        if(click || jump){opened=jump || !opened;storage->SetBool(id,opened);}
        const auto tween=ImGui::GetID("##folding");
        if(jump)storage->SetFloat(tween,1.f);
        float t=fold=ease(tween,opened?1.f:0.f,1.f,26.f);
        opened=opened || fold>.001f;
        float mid=origin.y+h*.5f;
        dl->AddText({origin.x+12,mid-ImGui::GetFontSize()*.5f},ImGui::GetColorU32(white),name);
        const ImVec2 center{origin.x+width-18,mid};
        float angle=t*1.57079633f;
        const auto p=[&](float x,float y){return ImVec2(center.x+x*std::cos(angle)-y*std::sin(angle),
                                                       center.y+x*std::sin(angle)+y*std::cos(angle));};
        const ImVec2 arrow[]={p(-2,-4),p(2,0),p(-2,4)};
        dl->AddPolyline(arrow,3,ImGui::GetColorU32(ImGui::IsItemHovered()?accent:muted),0,1.5f);
        if(ImGui::IsItemHovered())ImGui::SetMouseCursor(ImGuiMouseCursor_Hand);
        if(opened)dl->AddLine({origin.x+12,origin.y+h-2},{origin.x+width-12,origin.y+h-2},ImGui::GetColorU32(stroke));
        ImGui::Indent(8);
        ImGui::GetCurrentWindow()->ContentRegionRect.Max.x-=8;
        ImGui::PushStyleVar(ImGuiStyleVar_Alpha,ImGui::GetStyle().Alpha*(.3f+.7f*t));
        if(fold<1.f){
            float measured=storage->GetFloat(ImGui::GetID("##bodyHeight"),0.f);
            ImGui::PushClipRect({origin.x,origin.y+h},{origin.x+width,origin.y+h+measured*fold},true);
        }
    }
};

bool pin(bool pinned){
    auto p=ImGui::GetCursorScreenPos();
    float h=ImGui::GetFrameHeight();
    bool clicked=ImGui::InvisibleButton("##pin",{20,h},ImGuiButtonFlags_EnableNav);
    bool hover=ImGui::IsItemHovered();
    float t=ease(ImGui::GetID("##pinLight"),hover || pinned?1.f:0.f,pinned?1.f:0.f);
    auto* dl=ImGui::GetWindowDrawList();
    if(hover){
        ImGui::SetMouseCursor(ImGuiMouseCursor_Hand);
        ImGui::SetTooltip("%s",pinned?"Remove from Pinned":"Add to Pinned");
        dl->AddRectFilled({p.x,p.y+h*.5f-10},{p.x+20,p.y+h*.5f+10},IM_COL32(56,189,248,26),6);
    }
    glyph(dl,Mark::Pin,{p.x+2,p.y+h*.5f-8},16,ImGui::GetColorU32(mix(IM_COL32(116,124,141,196),accent,t)));
    ImGui::SameLine(0,4);
    return clicked;
}
} // namespace

ControlDeck::Catalog ControlDeck::catalog(bool env,const SceneObject* selected) const{
    Catalog results;
    results.reserve(controls().size());
    for(const auto& r:controls()){
        if(!r.available(env,selected))continue;
        std::string path=pages[r.page];
        path+=" / ";path+=r.group;
        if(std::string_view(r.group)!=r.title){path+=" / ";path+=r.title;}
        results.emplace_back(std::move(path),r.id);
    }
    return results;
}
void ControlDeck::reveal(const std::string& id){
    for(const auto& r:controls()){
        if(id!=r.id)continue;
        tab=r.page;
        listening=-1;
        target=id;
        flash=0;
        return;
    }
}

void ControlDeck::draw(World& world,RenderSystem& renderer,SceneObject* selected,Telemetry& hud,bool& blur,
                       float& uiScale,bool& snap,float& move,float& rotate,float& scale,Camera& cam){
    Context ctx{world,renderer,renderer.getSettings(),selected,hud,blur,uiScale,snap,move,rotate,scale,cam,*this,
                renderer.getEnvironment()!=nullptr};
    if(tab!=Settings && tab!=Pinned)listening=-1;
    auto& io=ImGui::GetIO();
    if(listening<0)conflict.clear();
    if(listening>=0){
        if(!ImGui::IsWindowFocused(ImGuiFocusedFlags_RootAndChildWindows) ||
           ImGui::IsMouseClicked(0) || ImGui::IsKeyPressed(ImGuiKey_Escape,false))listening=-1;
        else if(!io.KeyCtrl && !io.KeyAlt && !io.KeyShift && !io.KeySuper){
            for(int i=0;i<26;i++){
                if(!ImGui::IsKeyPressed(ImGuiKey(ImGuiKey_A+i),false))continue;
                char next=char('A'+i);
                auto other=keys.find(next);
                if(other!=std::string::npos && other!=size_t(listening)){
                    conflict=std::string(1,next)+" already controls "+actions[other];
                }else{keys[listening]=next;listening=-1;conflict.clear();}
                break;
            }
        }
    }

    ImGui::PushID(tab);
    if(tab==Physics || tab==Pinned){
        if(selected){
            ImGui::TextDisabled("Selection");
            ImGui::SameLine();
            ImGui::TextUnformatted(selected->name.c_str());
        }else if(tab==Physics)ImGui::TextWrapped("Select an object to inspect its physics components");
        ImGui::Spacing();
    }
    std::string_view focusGroup;
    if(!target.empty() && flash==0){
        for(const auto& r:controls())if(r.id==target && tab==r.page)focusGroup=r.group;
    }
    if(flash>0){
        flash-=io.DeltaTime;
        if(flash<=0){target.clear();flash=0;}
    }
    Card card;
    int visible=0;
    const auto& rows=controls();
    for(const auto& row:rows){
        if(tab!=row.page && (tab!=Pinned || !pins.count(row.id)))continue;
        if(!row.available(ctx.env,selected))continue;
        ++visible;
        if(card.heading!=row.group)card.start(row.group,focusGroup==row.group);
        if(!card.opened)continue;
        ImGui::PushID(row.id.c_str());
        auto a=ImGui::GetCursorScreenPos();
        bool pinned=pins.count(row.id)>0;
        if(pin(pinned)){
            if(pinned)pins.erase(row.id);else pins.insert(row.id);
        }
        auto* hint=inactive(row,ctx);
        ImGui::BeginDisabled(hint!=nullptr);
        ImGui::BeginGroup();
        row.edit(ctx,row.title);
        ImGui::EndGroup();
        ImGui::EndDisabled();
        if(hint && ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled))
            ImGui::SetTooltip("%s",hint);
        if(row.id==target){
            if(flash==0){ImGui::SetScrollHereY(.35f);flash=1.f;}
            auto b=ImGui::GetItemRectMax();
            auto* dl=card.dl;
            dl->AddRect({a.x-4,a.y-2},{card.origin.x+card.width-4,b.y+2},ImGui::GetColorU32(accent,flash*.8f),8);
        }
        if(listening>=0 && std::string_view(row.title)==actions[listening] && row.page==Settings){
            ImGui::TextWrapped("%s",conflict.empty()?"Press a letter or Esc to cancel":conflict.c_str());
        }
        ImGui::PopID();
    }
    card.finish();
    if(tab==Pinned && !visible){
        ImGui::TextWrapped("%s",pins.empty()?"Click a pin beside any setting to keep it here":
            "Pinned controls depend on the scene or the selected component");
    }
    if(tab==Pinned && visible<int(pins.size()) && !pins.empty()){
        ImGui::TextDisabled("Unavailable in this selection");
        for(const auto& row:rows){
            if(!pins.count(row.id) || row.available(ctx.env,selected))continue;
            ImGui::PushID(row.id.c_str());
            if(pin(true))pins.erase(row.id);
            ImGui::AlignTextToFramePadding();
            ImGui::TextDisabled("%s / %s",row.group,row.title);
            ImGui::PopID();
        }
    }
    ImGui::PopID();
    if(ctx.rebuild && selected)world.rebuildPhysicsBody(*selected);
    if(ctx.resetHistory)renderer.resetHistory();
}
} // namespace Flux::Studio
