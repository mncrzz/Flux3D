#pragma once
#include "scene/World.h"
#include "scene/PieceLibrary.h"
#include <initializer_list>

namespace Flux::Studio {
// A blank parameter denotes the section heading. All strings have static
// lifetime, so the palette can retain hits without holding SceneObject pointers.
template<class Callback>
inline void componentSearch(const SceneObject& item,Callback&& cb,const PieceLibrary* library=nullptr){
    const char* group="Object";
    auto section=[&](const char* title){group=title;cb(group,"");};
    auto fields=[&](std::initializer_list<const char*> names){
        for(const char* name:names)cb(group,name);
    };
    section("Object");
    fields({"Active","Name","Parent"});
    section("Transform");
    fields({"Position","Rotation","Scale"});

    const auto& mesh=item.mesh;
    const bool directCollision=!item.character.enabled && !item.softbody.enabled;
    auto shader=[&]{
        fields({"Shader graph"});
        if(mesh.materialGraph.empty())fields({"Create shader graph"});
        else fields({"Edit graph","Unlink"});
    };
    if(mesh.shape==ObjectShape::SetPiece){
        if(!library || library->get(mesh.part)){
            section("PBR mesh");
            fields({"Visible","Cast shadows"});
            if(!item.collider.enabled && directCollision && (!library || library->solid(mesh.part)))
                fields({"Mesh collision"});
            shader();
            fields({"Tint","UV tiling"});
            if(mesh.materialGraph.empty())fields({"Material"});
            fields({"Reset surface","Restore pose"});
        }
    }else if(mesh.enabled){
        section("Mesh renderer");
        fields({"Shape"});
        if(mesh.shape==ObjectShape::CustomModel)fields({"Model"});
        fields({"Cast shadows"});
        shader();
        const bool mapped=!mesh.materialOverride.empty();
        if(mesh.materialGraph.empty()){
            if(library || mapped)fields({"Material"});
            if(mapped)fields({"Tint","Rough scale","Metal scale"});
            else fields({"Preset","Base color","Roughness","Metallic"});
            fields({"Emission","Strength"});
        }
        fields({"Texture maps"});
        if(!mapped){
            fields({"Base map","Normal map"});
            // Distinguish the nested texture picker from the scalar Roughness.
            if(mesh.materialGraph.empty())fields({"Roughness map"});
        }
        fields({"UV tiling"});
    }

    if(item.collider.enabled && directCollision){
        section("Collider");
        fields({"Shape"});
        switch(item.collider.shape){
        case ColliderShape::Box:case ColliderShape::Plane:fields({"Size"});break;
        case ColliderShape::Mesh:fields({"Size","Convex hull"});break;
        case ColliderShape::Sphere:fields({"Radius"});break;
        case ColliderShape::Capsule:fields({"Radius","Tube height"});break;
        case ColliderShape::Cylinder:fields({"Radius","Height"});break;
        case ColliderShape::None:break;
        }
        fields({"Center","Trigger"});
    }
    if(item.rigidbody.enabled){
        section("Rigidbody");
        fields({"Kinematic"});
        if(!item.rigidbody.isKinematic)fields({"Mass","Gravity scale","Continuous"});
        fields({"Friction","Bounce","Linear drag","Angular drag","Lock rotation"});
        if(!item.collider.enabled || item.collider.shape==ColliderShape::None)fields({"Add box collider"});
        if(!item.rigidbody.isKinematic && item.rigidbody.mass>0)fields({"Impulse up"});
    }
    if(item.audio.enabled){
        section("Audio source");
        fields({"Sound Clip","Presets","Volume","Pitch","Loop","3D Audio","Preview Sound"});
    }
    if(item.particles.enabled){
        section("Particle system");
        fields({"Particle Texture","Emission Rate","Lifetime","Start Color","End Color","Start Size","End Size","Gravity"});
    }
    if(item.light.enabled){
        section("Light");
        fields({"Type","Light Color","Intensity"});
        if(item.light.type!=LightType::Directional)fields({"Range"});
        if(item.light.type==LightType::Spot)fields({"Spot Cutoff (deg)"});
    }
    if(item.script.enabled){
        section("Lua script");
        fields({"Script File"});
        if(!item.script.scriptPath.empty())fields({"Edit script"});
        fields({"New script"});
    }
    if(item.camera.enabled){
        section("Camera");
        fields({"Is Main Camera (Play Mode)","Projection",item.camera.orthographic?"Ortho Size":"FOV",
                "Near Plane","Far Plane","Roll Tilt (deg)","Controls & Motion","Mouse Sensitivity",
                "Smooth Follow","Shake Intensity","Shake Decay","Test Shake","Preview Effects in Editor",
                "Camera Effects","+ Add Effect"});
        // A stack can contain several instances of one effect. The result
        // navigates to the section, so only expose each label once.
        unsigned seen=0;
        for(const auto& effect:item.camera.effects){
            unsigned index=static_cast<unsigned>(effect.type);
            if(index>=32 || (seen&(1u<<index)))continue;
            seen|=1u<<index;
            switch(effect.type){
            case CameraEffectType::Vignette:fields({"Vignette","Strength"});break;
            case CameraEffectType::ChromaticAberration:fields({"Chromatic Aberration","Intensity"});break;
            case CameraEffectType::FilmGrain:fields({"Film Grain","Noise Amount"});break;
            case CameraEffectType::LensDistortion:fields({"Lens Distortion (Fisheye)","Distortion"});break;
            case CameraEffectType::Bloom:fields({"Bloom / Glow","Bloom Intensity","Threshold"});break;
            case CameraEffectType::ColorGrading:fields({"Color Grading","Contrast","Saturation","Exposure Mult","Tint Color"});break;
            case CameraEffectType::PixelateCRT:fields({"Pixelate & CRT","Pixel Size","Scanlines"});break;
            case CameraEffectType::Letterbox:fields({"Cinematic Letterbox","Bar Size"});break;
            case CameraEffectType::NightVision:fields({"Night Vision (NVG)","NVG Blend"});break;
            case CameraEffectType::Sharpen:fields({"Sharpen","Sharpness"});break;
            case CameraEffectType::RadialBlur:fields({"Radial Blur","Blur Strength"});break;
            }
        }
    }
    if(item.character.enabled){
        section("Character controller");
        fields({"Speed","Jump speed","Gravity","Radius","Height","Max slope","Step height",
                "Edge grace","Jump buffer","Grab objects"});
        if(item.character.canGrab)fields({"Range","Distance","Throw force"});
    }
    if(item.softbody.enabled){
        section("SoftBody (Jelly / Cloth / Rope)");
        fields({"SoftBody Shape","Resolution","Mass (kg)","Elastic Stiffness"});
        const auto shape=item.softbody.shape;
        const bool jelly=shape==SoftBodyShape::JellyCube || shape==SoftBodyShape::JellySphere;
        if(jelly)fields({"Jiggle / Shape Match","Volume Preserve","Internal Pressure"});
        fields({"Damping","Friction","Jelly Opacity"});
        if(item.softbody.opacity<.985f)fields({"Subsurface Glow"});
        fields({jelly?"Pin Bottom Base (Tabletop Jell-O)":"Pin Mode","Self Collision","Reset SoftBody Mesh"});
    }
    if(item.forceField.enabled){
        section("Physics Force Field");
        fields({"Field Type","Strength","Radius (m)","Axis / Wind Dir","Affect SoftBodies","Affect RigidBodies","Affect Player"});
    }
    if(item.joint.enabled){
        section("Physics Joint");
        fields({"Joint Type","Connected Body","Anchor","Connected Anchor","Axis","Low / Swing2","High / Swing1"});
        if(item.joint.type==JointType::ConeTwist)fields({"Twist Limit"});
        fields({"Disable Linked Collisions"});
    }
    if(item.ui.enabled){
        section("UI element");
        fields({"UI Type","Anchor","Visible","Z-Order","Pos Offset (px)","Size (px)"});
        const auto type=item.ui.type;
        if(type==UIElementType::Text || type==UIElementType::Button || type==UIElementType::ProgressBar)
            fields({"Text","Font Size","Text Align","Text Color"});
        if(type==UIElementType::Image)fields({"UI Image Texture","Image Tint"});
        if(type!=UIElementType::Text && type!=UIElementType::Image)fields({"Background Color"});
        if(type==UIElementType::Button)fields({"Hover/Click Color"});
        if(type==UIElementType::ProgressBar)fields({"Fill Color","Progress Value"});
        if(type!=UIElementType::Text)fields({"Border Color","Border Width","Corner Radius"});
    }
}
} // namespace Flux::Studio
