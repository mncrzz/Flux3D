#pragma once
#include <glm/glm.hpp>
#include <string>

struct GLFWwindow;
class Camera;
namespace Flux {
struct LaunchOptions;
struct RenderSettings;
class FrameCapture;
class World;
class RenderSystem;
class LuaEngine;
class ProjectManager;
class AudioEngine;
enum class GizmoMode { Move, Rotate, Scale };

// Optional tools shell. Players link neither Dear ImGui nor the editor library.
class EditorHost {
public:
    virtual ~EditorHost() = default;
    virtual bool initialize(GLFWwindow*)=0;
    virtual bool chooseProject(GLFWwindow*,const LaunchOptions&,FrameCapture&,unsigned,ProjectManager&,World&,RenderSettings&)=0;
    virtual void shutdown()=0;
    virtual void render(World&,RenderSystem&,LuaEngine&,ProjectManager&,Camera&,int,int,bool&,bool&)=0;
    virtual void setStatusMessage(const std::string&,bool)=0;
    virtual glm::ivec2 getViewportSize()const=0;
    virtual glm::vec2 getViewportImageMin()const=0;
    virtual bool isViewportHovered()const=0;
    virtual bool isWantTextInput()const=0;
    virtual glm::vec3 movementInput()const=0;
    virtual bool freezeSimulation()const=0;
    virtual bool advanceTick()const=0;
    virtual void finishFrame()=0;
    virtual bool mayClose()=0;
    virtual bool closeRequested()const=0;
    virtual void saveLayout(const std::string&)const=0;
    virtual const std::string& getSavedProjectDir()const=0;
    virtual int getSelectedObjectId()const=0;
    virtual GizmoMode getGizmoMode()const=0;
    virtual int getDraggingAxis()const=0;
    virtual void setAudioEngine(AudioEngine*)=0;
    virtual bool verifyEditing(World&,RenderSystem&,LuaEngine&)=0;
    virtual void previewPanel(const std::string&,int)=0;
};
} // namespace Flux
