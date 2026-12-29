#pragma once
#include "renderer/MaterialGraph.h"
#include <filesystem>
#include <vector>
#include <deque>
#include <string>
#include <optional>

struct ImFont;
namespace Flux {
class History;
class RenderSystem;
class ProjectManager;
struct SceneObject;
class GraphEditor {
public:
    void reset(RenderSystem&);
    void show(RenderSystem&,ProjectManager&,SceneObject*,History&,ImFont*);
    void open(const std::string& file);
    void createFrom(const SceneObject&);
    const std::string& currentFile()const{return file;}
    bool dirty()const{return modified;}
    bool focused()const{return focus;}
    void beginFrame(){focus=false;}
    bool save(ProjectManager&,RenderSystem&);
    std::string lastError;
private:
    using Graph=MaterialGraph;
    using K=Graph::Kind;
    using V=glm::vec2;
    Graph data;
    std::optional<Graph> currentGesture;
    std::deque<Graph> undoList,redoList;
    std::string file,saved,request,afterConfirm,newName,info;
    std::filesystem::file_time_type stamp{};
    bool initialized=false,modified=false,focus=false,fit=true,showPreview=true,cube=false,live=true;
    bool wantSaveAs=false,wantCreate=false,wantAssign=false,wantConfirm=false,viewCode=false;
    bool update=true,valid=false,previewDirty=true,animate=false;
    bool dragging=false,panning=false,movePreview=false;
    V pan{0},mouseAt{0},contextAt{0},dragDelta{0};
    float zoom=1,rotation=.28f;
    V canvasSize{0};
    bool autoFit=true;
    double noticeUntil=0,previewTick=0;
    int selected=0,wireNode=0,wirePort=-1,contextNode=0;
    int preset=1;
    unsigned previewTexture=0;
    char name[192]{},filter[80]{};
    std::string dialogError,generated;
    std::optional<Graph> fromMesh;
    void change(Graph&&,std::string,ProjectManager&);
    bool storeAs(const std::string&,bool,ProjectManager&,RenderSystem&);
    void load(const std::string&,ProjectManager&,RenderSystem&);
    void compile(RenderSystem&);
    void announce(const std::string&);
    void beforeEdit();
    void changed(bool shader=true);
    void finishEdit();
    void undo(bool redo);
    void dropNode(int id);
    void duplicate(int id);
    void cancelMotion();
    void assign(SceneObject*,History&);
    void dialogs(RenderSystem&,ProjectManager&,SceneObject*,History&);
    void canvas(ProjectManager&,ImFont*,bool add);
    void preview(RenderSystem&);
    void picker(ProjectManager&);
    void drawOptions(Graph::Node&,ProjectManager&,V,float,float,bool);
};
} // namespace Flux
